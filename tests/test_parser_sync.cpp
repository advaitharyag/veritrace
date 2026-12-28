#include "lexer.hpp"
#include "parser.hpp"
#include "source_sync.hpp"

#include <cmath>
#include <cstdio>
#include <string>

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

static const char* kDemoSource =
    "circuit \"demo\" {\n"
    "    power VCC_5V = 5.0V\n"
    "    power VCC_3V3 = 3.3V\n"
    "\n"
    "    U1 = part(\"AMS1117-3.3\")\n"
    "    U2 = part(\"MCU_CORTEX_M4\")\n"
    "    R1 = 10k { pkg: \"0603\", tol: 1%, max_power: 0.1W }\n"
    "    C1 = 100nF { pkg: \"0603\", rating: 25V }\n"
    "    D1 = part(\"LED_RED\") { vf: 2.0V, max_i: 20mA }\n"
    "    R_LED = 220\n"
    "\n"
    "    VCC_5V -- U1.VIN\n"
    "    VCC_5V -- C1 -- GND\n"
    "    U1.VOUT -- VCC_3V3\n"
    "    VCC_3V3 -- R1 -- adc_sense -- (C1, R_LED) -- GND\n"
    "\n"
    "    // Verilog RTL block coupled to an analog node\n"
    "    verilog pwm_drv \"hdl/pwm_controller.v\" {\n"
    "        param DUTY = 50\n"
    "        clock 100kHz\n"
    "        out pwm_out -> U2.PWM0 { vhigh: 3.3V, vlow: 0.0V, rout: 50ohm }\n"
    "    }\n"
    "\n"
    "    constraints {\n"
    "        net adc_sense { max_voltage: 3.3V, z0_target: 50ohm }\n"
    "        require decoupling on U1.VOUT within 5mm\n"
    "    }\n"
    "\n"
    "    simulate {\n"
    "        op\n"
    "        ac 1Hz to 1MHz points 60\n"
    "        tran 0 to 2ms step 5us\n"
    "    }\n"
    "\n"
    "    test \"adc_dc_bias\" {\n"
    "        voltage adc_sense = 3.33V +- 2%\n"
    "    }\n"
    "\n"
    "    board {\n"
    "        size 60mm, 40mm\n"
    "        stackup \"2L_FR4_1.6mm\" { er: 4.5, copper: 35um, dielectric: 1.53mm }\n"
    "        plane GND on B.Cu\n"
    "        keepout gnd_slot on B.Cu rect(28mm, 5mm, 4mm, 28mm)\n"
    "        place U1 at 12mm, 12mm rot 0\n"
    "        place R1 at 22mm, 14mm rot 90\n"
    "        testpoints auto from tests\n"
    "        route all width 0.25mm clearance 0.20mm\n"
    "    }\n"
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

static const Attr* find_attr(const std::vector<Attr>& attrs, const char* name) {
    for (const Attr& a : attrs) {
        if (a.name == name) {
            return &a;
        }
    }
    return nullptr;
}

static void test_parse_full_circuit(void) {
    ParseResult res;
    CHECK(vt_parse(kDemoSource, res));
    CHECK(res.ok);
    CHECK(res.diagnostics.empty());

    std::string joined;
    for (const Token& t : res.tokens) {
        joined += t.text;
    }
    CHECK(joined == kDemoSource);

    CHECK(res.circuit.name == "demo");

    CHECK(res.circuit.powers.size() == 2);
    if (res.circuit.powers.size() == 2) {
        CHECK(res.circuit.powers[0].name == "VCC_5V");
        CHECK_NEAR(res.circuit.powers[0].voltage, 5.0, 1e-12);
        CHECK(res.circuit.powers[1].name == "VCC_3V3");
        CHECK_NEAR(res.circuit.powers[1].voltage, 3.3, 1e-12);
    }

    CHECK(res.circuit.components.size() == 6);
    if (res.circuit.components.size() == 6) {
        CHECK(res.circuit.components[0].ref == "U1");
        CHECK(res.circuit.components[0].kind == CompKind::Part);
        CHECK(res.circuit.components[0].part_name == "AMS1117-3.3");
        CHECK(res.circuit.components[1].ref == "U2");
        CHECK(res.circuit.components[1].part_name == "MCU_CORTEX_M4");

        CHECK(res.circuit.components[2].ref == "R1");
        CHECK(res.circuit.components[2].kind == CompKind::Passive);
        CHECK_NEAR(res.circuit.components[2].value, 1e4, 1e-9);
        const Attr* pkg = find_attr(res.circuit.components[2].attrs, "pkg");
        CHECK(pkg != nullptr);
        if (pkg != nullptr) {
            CHECK(pkg->value.kind == AttrValue::Kind::Str);
            CHECK(pkg->value.str == "0603");
        }
        const Attr* tol = find_attr(res.circuit.components[2].attrs, "tol");
        CHECK(tol != nullptr);
        if (tol != nullptr) {
            CHECK(tol->value.kind == AttrValue::Kind::Num);
            CHECK_NEAR(tol->value.num, 0.01, 1e-15);
        }
        const Attr* max_power = find_attr(res.circuit.components[2].attrs, "max_power");
        CHECK(max_power != nullptr);
        if (max_power != nullptr) {
            CHECK_NEAR(max_power->value.num, 0.1, 1e-12);
        }

        CHECK(res.circuit.components[3].ref == "C1");
        CHECK_NEAR(res.circuit.components[3].value, 1e-7, 1e-15);

        CHECK(res.circuit.components[4].ref == "D1");
        CHECK(res.circuit.components[4].kind == CompKind::Part);
        CHECK(res.circuit.components[4].part_name == "LED_RED");
        const Attr* vf = find_attr(res.circuit.components[4].attrs, "vf");
        CHECK(vf != nullptr);
        if (vf != nullptr) {
            CHECK_NEAR(vf->value.num, 2.0, 1e-12);
        }
        const Attr* max_i = find_attr(res.circuit.components[4].attrs, "max_i");
        CHECK(max_i != nullptr);
        if (max_i != nullptr) {
            CHECK_NEAR(max_i->value.num, 0.02, 1e-15);
        }

        CHECK(res.circuit.components[5].ref == "R_LED");
        CHECK_NEAR(res.circuit.components[5].value, 220.0, 1e-12);
    }

    CHECK(res.circuit.connections.size() == 4);
    if (res.circuit.connections.size() == 4) {
        CHECK(res.circuit.connections[0].elems.size() == 2);
        if (res.circuit.connections[0].elems.size() == 2) {
            CHECK(res.circuit.connections[0].elems[0].kind == ConnChainElem::Kind::Ref);
            CHECK(res.circuit.connections[0].elems[0].name == "VCC_5V");
            CHECK(res.circuit.connections[0].elems[1].name == "U1.VIN");
        }
        CHECK(res.circuit.connections[3].elems.size() == 5);
        if (res.circuit.connections[3].elems.size() == 5) {
            const ConnChainElem& grp = res.circuit.connections[3].elems[3];
            CHECK(grp.kind == ConnChainElem::Kind::Group);
            CHECK(grp.members.size() == 2);
            if (grp.members.size() == 2) {
                CHECK(grp.members[0] == "C1");
                CHECK(grp.members[1] == "R_LED");
            }
        }
    }

    CHECK(res.circuit.verilogs.size() == 1);
    if (res.circuit.verilogs.size() == 1) {
        const VerilogBlock& vb = res.circuit.verilogs[0];
        CHECK(vb.name == "pwm_drv");
        CHECK(vb.file == "hdl/pwm_controller.v");
        CHECK(vb.params.size() == 1);
        if (vb.params.size() == 1) {
            CHECK(vb.params[0].name == "DUTY");
            CHECK_NEAR(vb.params[0].value, 50.0, 1e-12);
        }
        CHECK(vb.has_clock);
        CHECK_NEAR(vb.clock_hz, 1e5, 1e-9);
        CHECK(vb.outs.size() == 1);
        if (vb.outs.size() == 1) {
            CHECK(vb.outs[0].signal == "pwm_out");
            CHECK(vb.outs[0].target == "U2.PWM0");
            CHECK(vb.outs[0].has_vhigh);
            CHECK_NEAR(vb.outs[0].vhigh, 3.3, 1e-12);
            CHECK(vb.outs[0].has_vlow);
            CHECK_NEAR(vb.outs[0].vlow, 0.0, 1e-12);
            CHECK(vb.outs[0].has_rout);
            CHECK_NEAR(vb.outs[0].rout, 50.0, 1e-12);
        }
    }

    CHECK(res.circuit.net_constraints.size() == 1);
    if (res.circuit.net_constraints.size() == 1) {
        CHECK(res.circuit.net_constraints[0].net == "adc_sense");
        const Attr* max_voltage =
            find_attr(res.circuit.net_constraints[0].attrs, "max_voltage");
        CHECK(max_voltage != nullptr);
        if (max_voltage != nullptr) {
            CHECK_NEAR(max_voltage->value.num, 3.3, 1e-12);
        }
        const Attr* z0 = find_attr(res.circuit.net_constraints[0].attrs, "z0_target");
        CHECK(z0 != nullptr);
        if (z0 != nullptr) {
            CHECK_NEAR(z0->value.num, 50.0, 1e-12);
        }
    }

    CHECK(res.circuit.require_specs.size() == 1);
    if (res.circuit.require_specs.size() == 1) {
        CHECK(res.circuit.require_specs[0].target == "U1.VOUT");
        CHECK_NEAR(res.circuit.require_specs[0].distance, 5e-3, 1e-15);
    }

    CHECK(res.circuit.sim.op);
    CHECK(res.circuit.sim.has_ac);
    CHECK_NEAR(res.circuit.sim.ac_f0, 1.0, 1e-12);
    CHECK_NEAR(res.circuit.sim.ac_f1, 1e6, 1e-3);
    CHECK(res.circuit.sim.ac_points == 60);
    CHECK(res.circuit.sim.has_tran);
    CHECK_NEAR(res.circuit.sim.tran_t0, 0.0, 1e-12);
    CHECK_NEAR(res.circuit.sim.tran_t1, 2e-3, 1e-15);
    CHECK_NEAR(res.circuit.sim.tran_step, 5e-6, 1e-18);

    CHECK(res.circuit.tests.size() == 1);
    if (res.circuit.tests.size() == 1) {
        CHECK(res.circuit.tests[0].name == "adc_dc_bias");
        CHECK(res.circuit.tests[0].checks.size() == 1);
        if (res.circuit.tests[0].checks.size() == 1) {
            const TestCheck& check = res.circuit.tests[0].checks[0];
            CHECK(check.net == "adc_sense");
            CHECK_NEAR(check.value, 3.33, 1e-12);
            CHECK(check.tol_is_pct);
            CHECK_NEAR(check.tol, 0.02, 1e-15);
        }
    }

    const BoardSpec& board = res.circuit.board;
    CHECK(board.has_size);
    CHECK_NEAR(board.size_w_m, 60e-3, 1e-15);
    CHECK_NEAR(board.size_h_m, 40e-3, 1e-15);
    CHECK(board.has_stackup);
    CHECK(board.stackup.name == "2L_FR4_1.6mm");
    CHECK_NEAR(board.stackup.er, 4.5, 1e-12);
    CHECK_NEAR(board.stackup.copper_m, 35e-6, 1e-18);
    CHECK_NEAR(board.stackup.dielectric_m, 1.53e-3, 1e-15);

    CHECK(board.planes.size() == 1);
    if (board.planes.size() == 1) {
        CHECK(board.planes[0].net == "GND");
        CHECK(board.planes[0].layer == "B.Cu");
    }

    CHECK(board.keepouts.size() == 1);
    if (board.keepouts.size() == 1) {
        CHECK(board.keepouts[0].name == "gnd_slot");
        CHECK(board.keepouts[0].layer == "B.Cu");
        CHECK_NEAR(board.keepouts[0].x_m, 28e-3, 1e-15);
        CHECK_NEAR(board.keepouts[0].y_m, 5e-3, 1e-15);
        CHECK_NEAR(board.keepouts[0].w_m, 4e-3, 1e-15);
        CHECK_NEAR(board.keepouts[0].h_m, 28e-3, 1e-15);
    }

    CHECK(board.places.size() == 2);
    if (board.places.size() == 2) {
        CHECK(board.places[0].ref == "U1");
        CHECK_NEAR(board.places[0].x_mm, 12e-3, 1e-15);
        CHECK_NEAR(board.places[0].y_mm, 12e-3, 1e-15);
        CHECK_NEAR(board.places[0].rot_deg, 0.0, 1e-12);
        CHECK(board.places[1].ref == "R1");
        CHECK_NEAR(board.places[1].x_mm, 22e-3, 1e-15);
        CHECK_NEAR(board.places[1].y_mm, 14e-3, 1e-15);
        CHECK_NEAR(board.places[1].rot_deg, 90.0, 1e-12);
    }

    CHECK(board.has_testpoints);
    CHECK(board.testpoints_mode == "auto");
    CHECK(board.testpoints_from == "tests");
    CHECK(board.has_route);
    CHECK(board.route.scope == "all");
    CHECK_NEAR(board.route.width_m, 0.25e-3, 1e-15);
    CHECK_NEAR(board.route.clearance_m, 0.20e-3, 1e-15);

    CHECK(res.modules.size() == 1);
    if (res.modules.size() == 1) {
        const ModuleDef& mod = res.modules[0];
        CHECK(mod.name == "divider");
        CHECK(mod.params.size() == 2);
        if (mod.params.size() == 2) {
            CHECK(mod.params[0].name == "TOP");
            CHECK_NEAR(mod.params[0].value, 1e4, 1e-9);
            CHECK(mod.params[1].name == "BOT");
            CHECK_NEAR(mod.params[1].value, 2e4, 1e-9);
        }
        CHECK(mod.components.size() == 2);
        if (mod.components.size() == 2) {
            CHECK(mod.components[0].ref == "R1");
            CHECK(mod.components[0].value_is_param);
            CHECK(mod.components[0].param_name == "TOP");
            CHECK(mod.components[1].ref == "R2");
            CHECK(mod.components[1].value_is_param);
            CHECK(mod.components[1].param_name == "BOT");
        }
        CHECK(mod.connections.size() == 2);
        if (mod.connections.size() == 2) {
            CHECK(mod.connections[0].elems.size() == 3);
            if (mod.connections[0].elems.size() == 3) {
                CHECK(mod.connections[0].elems[0].name == "VIN");
            }
            CHECK(mod.connections[1].elems.size() == 3);
            if (mod.connections[1].elems.size() == 3) {
                CHECK(mod.connections[1].elems[2].name == "GND");
            }
        }
    }
}

static void test_parse_errors(void) {
    ParseResult res;

    CHECK(!vt_parse("circuit \"x\" { power V = 5V", res));
    CHECK(!res.diagnostics.empty());

    CHECK(!vt_parse("circuit \"x\" { foo bar }", res));
    CHECK(!res.diagnostics.empty());

    CHECK(!vt_parse("", res));
    CHECK(!res.diagnostics.empty());

    CHECK(!vt_parse("circuit \"x\" { power V = 5x }", res));
    bool found_suffix = false;
    for (const Diagnostic& d : res.diagnostics) {
        if (d.message.find("invalid SI suffix") != std::string::npos) {
            found_suffix = true;
        }
    }
    CHECK(found_suffix);

    CHECK(vt_parse(kDemoSource, res));
    CHECK(res.ok);
    CHECK(res.diagnostics.empty());
}

static void test_source_sync(void) {
    std::string src =
        "// board layout\n"
        "board {\n"
        "    place U1 at 12mm, 12mm rot 0\n"
        "    place R1 at 22mm, 14mm rot 90  /* keep */\n"
        "}\n";
    SourceSync sync(src);

    std::vector<PlaceSpan> places = sync.collect_places();
    CHECK(places.size() == 2);
    if (places.size() == 2) {
        CHECK(places[0].ref == "U1");
        CHECK(places[1].ref == "R1");
        CHECK(src.substr(places[0].x_start, places[0].x_end - places[0].x_start) == "12mm");
        CHECK(src.substr(places[0].y_start, places[0].y_end - places[0].y_start) == "12mm");
        CHECK(src.substr(places[0].rot_start, places[0].rot_end - places[0].rot_start) == "0");
        CHECK(src.substr(places[1].x_start, places[1].x_end - places[1].x_start) == "22mm");
        CHECK(src.substr(places[1].rot_start, places[1].rot_end - places[1].rot_start) == "90");
    }

    std::string out;
    CHECK(sync.set_place("U1", 15.5, 20.0, 45.0, out));
    CHECK(out.find("place U1 at 15.5mm, 20mm rot 45") != std::string::npos);
    CHECK(out.find("place R1 at 22mm, 14mm rot 90") != std::string::npos);
    CHECK(out.find("/* keep */") != std::string::npos);
    CHECK(out.find("// board layout") != std::string::npos);

    std::string out2;
    CHECK(!sync.set_place("NOPE", 1.0, 2.0, 3.0, out2));

    std::string out3;
    CHECK(sync.patch(0, 2, "XY", out3));
    CHECK(out3 == "XY" + src.substr(2));
    CHECK(!sync.patch(5, 2, "x", out3));
    CHECK(!sync.patch(0, src.size() + 1, "x", out3));

    CHECK(SourceSync::format_mm(12.0) == "12mm");
    CHECK(SourceSync::format_mm(12.5) == "12.5mm");
    CHECK(SourceSync::format_rot(90.0) == "90");
}

static void test_sync_roundtrip(void) {
    ParseResult before;
    CHECK(vt_parse(kDemoSource, before));
    CHECK(before.ok);

    SourceSync sync(kDemoSource);
    std::string out;
    CHECK(sync.set_place("R1", 30.0, 18.25, -90.0, out));

    ParseResult after;
    CHECK(vt_parse(out, after));
    CHECK(after.ok);
    CHECK(after.circuit.board.places.size() == 2);
    if (after.circuit.board.places.size() == 2) {
        CHECK(after.circuit.board.places[0].ref == "U1");
        CHECK_NEAR(after.circuit.board.places[0].x_mm, 12e-3, 1e-15);
        CHECK(after.circuit.board.places[1].ref == "R1");
        CHECK_NEAR(after.circuit.board.places[1].x_mm, 30.0e-3, 1e-12);
        CHECK_NEAR(after.circuit.board.places[1].y_mm, 18.25e-3, 1e-12);
        CHECK_NEAR(after.circuit.board.places[1].rot_deg, -90.0, 1e-12);
    }
    CHECK(out.find("// Verilog RTL block") != std::string::npos);
    CHECK(out.find("test \"adc_dc_bias\"") != std::string::npos);
}

int main(void) {
    test_parse_full_circuit();
    test_parse_errors();
    test_source_sync();
    test_sync_roundtrip();

    if (g_failures != 0) {
        std::printf("parser sync tests: %d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("parser sync tests: all passed\n");
    return 0;
}