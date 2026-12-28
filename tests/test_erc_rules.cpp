#include "erc.hpp"
#include "netlist.hpp"
#include "parser.hpp"
#include "parts_db.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace vtrace;

static int g_failures = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_failures++;                                               \
        }                                                               \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                    \
    do {                                                                         \
        double _a = (a), _b = (b);                                               \
        if (!(fabs(_a - _b) <= (tol))) {                                         \
            std::printf("FAIL %s:%d: %s vs %s: %.12g != %.12g (tol %.3g)\n",     \
                        __FILE__, __LINE__, #a, #b, _a, _b, (double)(tol));      \
            g_failures++;                                                        \
        }                                                                        \
    } while (0)

static const char* kClean =
    "circuit \"clean\" {\n"
    "    power VCC_5V = 5.0V\n"
    "    U1 = part(\"AMS1117-3.3\")\n"
    "    C_IN = 10uF { pkg: \"0805\" }\n"
    "    C_OUT = 22uF { pkg: \"0805\" }\n"
    "    VCC_5V -- C_IN -- GND\n"
    "    VCC_5V -- U1.VIN\n"
    "    U1.VOUT -- C_OUT -- GND\n"
    "    U1.GND -- GND\n"
    "}\n";

static const char* kOvervoltage =
    "circuit \"ov\" {\n"
    "    power VCC_5V = 5.0V\n"
    "    U2 = part(\"MCU_CORTEX_M4\")\n"
    "    C1 = 100n\n"
    "    VCC_5V -- C1 -- GND\n"
    "    VCC_5V -- U2.VDD\n"
    "    U2.VSS -- GND\n"
    "}\n";

static const char* kLogic =
    "circuit \"logic\" {\n"
    "    power VCC_5V = 5.0V\n"
    "    power VCC_3V3 = 3.3V\n"
    "    U4 = part(\"OPAMP_LM358\")\n"
    "    U2 = part(\"MCU_CORTEX_M4\")\n"
    "    VCC_5V -- U4.V+\n"
    "    U4.V- -- GND\n"
    "    U4.OUT -- U2.RESET\n"
    "    VCC_3V3 -- U2.VDD\n"
    "    U2.VSS -- GND\n"
    "    C1 = 100n\n"
    "    VCC_3V3 -- C1 -- GND\n"
    "}\n";

static const char* kShort =
    "circuit \"short\" {\n"
    "    power VCC_5V = 5.0V\n"
    "    power VCC_3V3 = 3.3V\n"
    "    VCC_5V -- VCC_3V3\n"
    "}\n";

static const char* kPullup =
    "circuit \"pullup\" {\n"
    "    power VCC_3V3 = 3.3V\n"
    "    U2 = part(\"MCU_CORTEX_M4\")\n"
    "    C1 = 100n\n"
    "    VCC_3V3 -- C1 -- GND\n"
    "    VCC_3V3 -- U2.VDD\n"
    "    U2.VSS -- GND\n"
    "    U2.SDA -- i2c_sda\n"
    "}\n";

static const char* kOverload =
    "circuit \"load\" {\n"
    "    power VCC_3V3 = 3.3V\n"
    "    U1 = part(\"AMS1117-3.3\")\n"
    "    C1 = 10uF\n"
    "    C2 = 10uF\n"
    "    VCC_3V3 -- C1 -- GND\n"
    "    VCC_3V3 -- U1.VIN\n"
    "    U1.VOUT -- C2 -- GND\n"
    "    U1.GND -- GND\n"
    "}\n";

static const char* kChains =
    "circuit \"chains\" {\n"
    "    power VCC = 3.3V\n"
    "    U2 = part(\"MCU_CORTEX_M4\")\n"
    "    D1 = part(\"LED_RED\")\n"
    "    C1 = 100n\n"
    "    R_LED = 220\n"
    "    R1 = 1k\n"
    "    R2 = 2.2k\n"
    "    R3 = 3.3k\n"
    "    VCC -- C1 -- GND\n"
    "    VCC -- U2.VDD\n"
    "    U2.VSS -- GND\n"
    "    VCC -- R1 -- mid -- (R2, R3) -- GND\n"
    "    U2.PWM0 -- R_LED -- D1.A\n"
    "}\n";

static const char* kModule =
    "circuit \"mods\" {\n"
    "    DIV1 = module(\"divider\") { top: 4.7k }\n"
    "}\n"
    "\n"
    "module divider {\n"
    "    param TOP = 10k\n"
    "    param BOT = 20k\n"
    "    R1 = TOP\n"
    "    R2 = BOT\n"
    "    VIN -- R1 -- MID\n"
    "    MID -- R2 -- GND\n"
    "}\n";

static const char* kUnknownPart =
    "circuit \"bad\" {\n"
    "    U9 = part(\"NOPE_PART\")\n"
    "    U9.GND -- GND\n"
    "}\n";

static const char* kUnknownModule =
    "circuit \"bad2\" {\n"
    "    X1 = module(\"nope\")\n"
    "}\n";

static int count_rule(const std::vector<ErcDiagnostic>& diags, const char* rule) {
    int n = 0;
    for (const ErcDiagnostic& d : diags) {
        if (d.rule == rule) {
            n++;
        }
    }
    return n;
}

static const ErcDiagnostic* find_diag(const std::vector<ErcDiagnostic>& diags,
                                      const char* rule, const char* ref,
                                      const char* pin) {
    for (const ErcDiagnostic& d : diags) {
        if (d.rule != rule) {
            continue;
        }
        if (ref != nullptr && d.ref != ref) {
            continue;
        }
        if (pin != nullptr && d.pin != pin) {
            continue;
        }
        return &d;
    }
    return nullptr;
}

static std::string pin_net(const Netlist& nl, const std::string& ref,
                           const std::string& pin_name) {
    for (const NetlistPin& p : nl.pins) {
        if (p.ref == ref && p.pin == pin_name) {
            return p.net;
        }
    }
    return std::string();
}

static void test_clean(void) {
    PartsDb db;
    ParseResult parsed;
    CHECK(vt_parse(kClean, parsed));
    Netlist nl;
    vt_build_netlist(parsed, db, nl);
    CHECK(nl.diags.empty());
    CHECK(nl.has_gnd);
    auto rail = nl.rails.find("VCC_5V");
    CHECK(rail != nl.rails.end());
    if (rail != nl.rails.end()) {
        CHECK_NEAR(rail->second, 5.0, 1e-12);
    }

    ErcContext ctx;
    std::vector<ErcDiagnostic> diags;
    vt_run_erc(nl, db, ctx, diags);
    CHECK(diags.empty());
}

static void test_overvoltage(void) {
    PartsDb db;
    ParseResult parsed;
    CHECK(vt_parse(kOvervoltage, parsed));
    Netlist nl;
    vt_build_netlist(parsed, db, nl);
    CHECK(nl.diags.empty());

    ErcContext ctx;
    std::vector<ErcDiagnostic> diags;
    vt_run_erc(nl, db, ctx, diags);

    const ErcDiagnostic* ov = find_diag(diags, "overvoltage", "U2", "VDD");
    CHECK(ov != nullptr);
    if (ov != nullptr) {
        CHECK(ov->severity == ErcSeverity::Error);
        CHECK(ov->line > 0);
        CHECK(!ov->datasheet_ref.empty());
    }
    CHECK(find_diag(diags, "floating_input", "U2", "RESET") != nullptr);
    CHECK(count_rule(diags, "overvoltage") == 1);
    CHECK(count_rule(diags, "missing_decoupling") == 0);
    CHECK(diags.size() == 2);
}

static void test_logic_mismatch(void) {
    PartsDb db;
    ParseResult parsed;
    CHECK(vt_parse(kLogic, parsed));
    Netlist nl;
    vt_build_netlist(parsed, db, nl);
    CHECK(nl.diags.empty());

    ErcContext ctx;
    std::vector<ErcDiagnostic> diags;
    vt_run_erc(nl, db, ctx, diags);

    const ErcDiagnostic* lm = find_diag(diags, "logic_mismatch", "U2", "RESET");
    CHECK(lm != nullptr);
    if (lm != nullptr) {
        CHECK(lm->severity == ErcSeverity::Error);
    }
    CHECK(count_rule(diags, "floating_input") == 2);
    CHECK(find_diag(diags, "missing_decoupling", "U4", "V+") != nullptr);
    CHECK(count_rule(diags, "overvoltage") == 0);
}

static void test_short_rail(void) {
    PartsDb db;
    ParseResult parsed;
    CHECK(vt_parse(kShort, parsed));
    Netlist nl;
    vt_build_netlist(parsed, db, nl);
    CHECK(nl.diags.empty());
    CHECK(nl.shorts.size() == 1);
    if (nl.shorts.size() == 1) {
        CHECK(nl.shorts[0].net_a == "VCC_5V");
        CHECK(nl.shorts[0].net_b == "VCC_3V3");
    }

    ErcContext ctx;
    std::vector<ErcDiagnostic> diags;
    vt_run_erc(nl, db, ctx, diags);
    CHECK(diags.size() == 1);
    if (diags.size() == 1) {
        CHECK(diags[0].rule == "shorted_rail");
        CHECK(diags[0].severity == ErcSeverity::Error);
    }
}

static void test_missing_pullup(void) {
    PartsDb db;
    ParseResult parsed;
    CHECK(vt_parse(kPullup, parsed));
    Netlist nl;
    vt_build_netlist(parsed, db, nl);
    CHECK(nl.diags.empty());

    ErcContext ctx;
    std::vector<ErcDiagnostic> diags;
    vt_run_erc(nl, db, ctx, diags);

    CHECK(find_diag(diags, "missing_pullup", "U2", "SDA") != nullptr);
    CHECK(count_rule(diags, "missing_pullup") == 1);
    CHECK(count_rule(diags, "floating_input") == 1);
    CHECK(count_rule(diags, "overvoltage") == 0);
    CHECK(diags.size() == 2);
    for (const ErcDiagnostic& d : diags) {
        CHECK(d.severity == ErcSeverity::Warning);
    }
}

static void test_power_current_overload(void) {
    PartsDb db;
    ParseResult parsed;
    CHECK(vt_parse(kOverload, parsed));
    Netlist nl;
    vt_build_netlist(parsed, db, nl);
    CHECK(nl.diags.empty());

    ErcContext ctx;
    ctx.component_power_w["U1"] = 2.0;
    ctx.pin_current_ma["U1.VIN"] = 1500.0;

    std::vector<ErcDiagnostic> diags;
    vt_run_erc(nl, db, ctx, diags);

    const ErcDiagnostic* po = find_diag(diags, "power_overload", "U1", nullptr);
    CHECK(po != nullptr);
    if (po != nullptr) {
        CHECK(po->severity == ErcSeverity::Error);
        CHECK(po->line > 0);
    }
    const ErcDiagnostic* co = find_diag(diags, "current_overload", "U1", "VIN");
    CHECK(co != nullptr);
    if (co != nullptr) {
        CHECK(co->severity == ErcSeverity::Error);
        CHECK(!co->datasheet_ref.empty());
    }
    CHECK(diags.size() == 2);
}

static void test_chain_resolution(void) {
    PartsDb db;
    ParseResult parsed;
    CHECK(vt_parse(kChains, parsed));
    Netlist nl;
    vt_build_netlist(parsed, db, nl);
    CHECK(nl.diags.empty());

    const NetlistComp* r1 = vt_netlist_find_comp(nl, "R1");
    CHECK(r1 != nullptr);
    if (r1 != nullptr) {
        CHECK(r1->net_a == "VCC");
        CHECK(r1->net_b == "mid");
    }
    const NetlistComp* r2 = vt_netlist_find_comp(nl, "R2");
    CHECK(r2 != nullptr);
    if (r2 != nullptr) {
        CHECK(r2->net_a == "mid");
        CHECK(r2->net_b == "GND");
    }
    const NetlistComp* r3 = vt_netlist_find_comp(nl, "R3");
    CHECK(r3 != nullptr);
    if (r3 != nullptr) {
        CHECK(r3->net_a == "mid");
        CHECK(r3->net_b == "GND");
    }
    const NetlistComp* rled = vt_netlist_find_comp(nl, "R_LED");
    CHECK(rled != nullptr);
    if (rled != nullptr) {
        CHECK(rled->net_a == "U2.PWM0");
        CHECK(rled->net_b == "D1.A");
    }
    CHECK(pin_net(nl, "U2", "PWM0") == "U2.PWM0");
    CHECK(pin_net(nl, "D1", "A") == "D1.A");

    ErcContext ctx;
    std::vector<ErcDiagnostic> diags;
    vt_run_erc(nl, db, ctx, diags);
    CHECK(count_rule(diags, "floating_input") == 1);
    CHECK(find_diag(diags, "floating_input", "U2", "RESET") != nullptr);
    for (const ErcDiagnostic& d : diags) {
        CHECK(d.severity == ErcSeverity::Warning);
    }
}

static void test_module_expansion(void) {
    PartsDb db;
    ParseResult parsed;
    CHECK(vt_parse(kModule, parsed));
    Netlist nl;
    vt_build_netlist(parsed, db, nl);
    CHECK(nl.diags.empty());
    CHECK(nl.comps.size() == 2);

    const NetlistComp* r1 = vt_netlist_find_comp(nl, "DIV1.R1");
    CHECK(r1 != nullptr);
    if (r1 != nullptr) {
        CHECK_NEAR(r1->value, 4.7e3, 1e-9);
        CHECK(r1->category == "resistor");
        CHECK(r1->net_a == "VIN");
        CHECK(r1->net_b == "MID");
    }
    const NetlistComp* r2 = vt_netlist_find_comp(nl, "DIV1.R2");
    CHECK(r2 != nullptr);
    if (r2 != nullptr) {
        CHECK_NEAR(r2->value, 2e4, 1e-9);
        CHECK(r2->net_a == "MID");
        CHECK(r2->net_b == "GND");
    }
    CHECK(nl.has_gnd);

    ErcContext ctx;
    std::vector<ErcDiagnostic> diags;
    vt_run_erc(nl, db, ctx, diags);
    CHECK(diags.empty());
}

static void test_unknown_refs(void) {
    PartsDb db;
    ParseResult parsed;

    CHECK(vt_parse(kUnknownPart, parsed));
    Netlist nl;
    vt_build_netlist(parsed, db, nl);
    CHECK(nl.diags.size() == 1);
    if (nl.diags.size() == 1) {
        CHECK(nl.diags[0].find("unknown part 'NOPE_PART'") != std::string::npos);
    }
    ErcContext ctx;
    std::vector<ErcDiagnostic> diags;
    vt_run_erc(nl, db, ctx, diags);
    CHECK(diags.empty());

    CHECK(vt_parse(kUnknownModule, parsed));
    Netlist nl2;
    vt_build_netlist(parsed, db, nl2);
    CHECK(nl2.diags.size() == 1);
    if (nl2.diags.size() == 1) {
        CHECK(nl2.diags[0].find("unknown module 'nope'") != std::string::npos);
    }
}

int main(void) {
    test_clean();
    test_overvoltage();
    test_logic_mismatch();
    test_short_rail();
    test_missing_pullup();
    test_power_current_overload();
    test_chain_resolution();
    test_module_expansion();
    test_unknown_refs();

    if (g_failures != 0) {
        std::printf("erc rule tests: %d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("erc rule tests: all passed\n");
    return 0;
}