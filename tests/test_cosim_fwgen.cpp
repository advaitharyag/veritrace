#include "bench_gen.hpp"
#include "cosim.hpp"
#include "fw_gen.hpp"
#include "netlist.hpp"
#include "parser.hpp"
#include "parts_db.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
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

#define CHECK_NEAR(a, b, tol)                                                \
    do {                                                                     \
        double _a = (a), _b = (b);                                           \
        if (!(std::fabs(_a - _b) <= (tol))) {                                \
            std::printf("FAIL %s:%d: %s vs %s: %.12g != %.12g (tol %.3g)\n", \
                        __FILE__, __LINE__, #a, #b, _a, _b, (double)(tol));  \
            g_failures++;                                                    \
        }                                                                    \
    } while (0)

#ifndef VT_SOURCE_DIR
#define VT_SOURCE_DIR "."
#endif

#ifndef VT_C_COMPILER
#define VT_C_COMPILER "gcc"
#endif

static std::string src_path(const char* rel) {
    return std::string(VT_SOURCE_DIR) + "/" + rel;
}

static std::string read_file(const std::string& path) {
    std::ifstream in(path.c_str(), std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

static bool file_exists(const std::string& path) {
    std::ifstream in(path.c_str());
    return in.good();
}

static int count_high(const std::vector<int>& levels, size_t from, size_t to) {
    int n = 0;
    for (size_t i = from; i < to && i < levels.size(); i++) {
        if (levels[i]) {
            n++;
        }
    }
    return n;
}

static int count_transitions(const std::vector<int>& levels) {
    int n = 0;
    for (size_t i = 1; i < levels.size(); i++) {
        if (levels[i] != levels[i - 1]) {
            n++;
        }
    }
    return n;
}

/* Returns the number of differing samples, or -1 on shape mismatch. */
static int compare_signals(const CosimResult& a, const CosimResult& b) {
    if (a.signals.size() != b.signals.size()) {
        return -1;
    }
    int mismatches = 0;
    for (size_t s = 0; s < a.signals.size(); s++) {
        if (a.signals[s].levels.size() != b.signals[s].levels.size()) {
            return -1;
        }
        for (size_t k = 0; k < a.signals[s].levels.size(); k++) {
            if (a.signals[s].levels[k] != b.signals[s].levels[k]) {
                mismatches++;
            }
        }
    }
    return mismatches;
}

static int compile_c99(const std::string& source, const std::string& obj) {
    std::string cmd = "\"" + std::string(VT_C_COMPILER) +
                      "\" -std=c99 -Wall -Wextra -pedantic -c \"" + source +
                      "\" -o \"" + obj + "\"";
#ifdef _WIN32
    /* cmd /c needs the whole line in an extra quote pair when the command
       starts with a quoted program path */
    cmd = "\"" + cmd + "\"";
#endif
    return std::system(cmd.c_str());
}

static const char* kFwVtc =
    "circuit \"fwgen_demo\" {\n"
    "    power VCC_5V = 5.0V\n"
    "    power VCC_3V3 = 3.3V\n"
    "    R1 = 20k\n"
    "    R2 = 10k\n"
    "    C1 = 100n\n"
    "    VCC_5V -- R1 -- adc_sense -- R2 -- GND\n"
    "    VCC_3V3 -- C1 -- GND\n"
    "    test \"rail_3v3\" {\n"
    "        voltage VCC_3V3 = 3.3V +- 3%\n"
    "    }\n"
    "    test \"adc_bias\" {\n"
    "        voltage adc_sense = 1.6667V +- 2%\n"
    "    }\n"
    "    board {\n"
    "        size 60mm, 40mm\n"
    "        place R1 at 12.5mm, 8mm rot 0\n"
    "    }\n"
    "}\n";

int main() {
    std::string err;
    std::error_code ec;
    std::filesystem::create_directories("out/fwgen_demo", ec);

    /* ---- 1. Verilog module parse ---- */
    VlogModuleInfo pwm_info;
    bool ok_parse =
        vt_cosim_parse_module(src_path("hdl/pwm_controller.v"), pwm_info, err);
    CHECK(ok_parse);
    CHECK(pwm_info.name == "pwm_controller");
    CHECK(pwm_info.ports.size() == 4);
    CHECK(pwm_info.param_names.size() == 4);
    if (pwm_info.ports.size() == 4) {
        CHECK(pwm_info.ports[0].name == "clk" && pwm_info.ports[0].is_input);
        CHECK(pwm_info.ports[1].name == "rst_n" && pwm_info.ports[1].is_input);
        CHECK(pwm_info.ports[2].name == "pwm_hi" &&
              pwm_info.ports[2].is_output);
        CHECK(pwm_info.ports[3].name == "pwm_lo" &&
              pwm_info.ports[3].is_output);
    }

    /* ---- 2. PWM co-simulation with the builtin evaluator ---- */
    std::map<std::string, double> params;
    params["CNT_W"] = 8;
    params["PERIOD"] = 100;
    params["DUTY"] = 50;
    params["DEADTIME"] = 4;
    CosimOptions opts;
    opts.t_stop = 1e-3;
    opts.input_defaults["rst_n"] = 1;

    CosimResult pwm;
    bool ok_pwm = vt_cosim_run_builtin(src_path("hdl/pwm_controller.v"),
                                       params, 100e3, opts.t_stop, opts, pwm,
                                       err);
    CHECK(ok_pwm);
    if (ok_pwm) {
        CHECK(!pwm.from_iverilog);
        CHECK(pwm.times.size() == 101);
        CHECK(pwm.signals.size() == 2);
        if (pwm.signals.size() == 2 &&
            pwm.signals[0].levels.size() == 101 &&
            pwm.signals[1].levels.size() == 101) {
            const std::vector<int>& hi = pwm.signals[0].levels;
            const std::vector<int>& lo = pwm.signals[1].levels;
            CHECK(pwm.signals[0].name == "pwm_hi");
            CHECK(pwm.signals[1].name == "pwm_lo");
            CHECK(hi[0] == 0);
            CHECK(lo[0] == 0);
            CHECK(hi[1] == 1);
            /* one PWM period = PERIOD clock cycles; both outputs are high
               for DUTY - DEADTIME cycles (46 of 100) */
            CHECK(count_high(hi, 1, 101) == 46);
            CHECK(count_high(lo, 1, 101) == 46);
            bool overlap = false;
            for (size_t k = 0; k < 101; k++) {
                if (hi[k] && lo[k]) {
                    overlap = true;
                }
            }
            CHECK(!overlap);
            CHECK(count_transitions(hi) == 2);
            CHECK_NEAR(pwm.times[100], 1e-3, 1e-12);
        }
    }

    /* ---- 3. fault_latch FSM with an input stimulus ---- */
    VlogModuleInfo latch_info;
    CHECK(vt_cosim_parse_module(src_path("hdl/fault_latch.v"), latch_info,
                                err));
    CHECK(latch_info.name == "fault_latch");
    CosimOptions fopts;
    fopts.t_stop = 1e-4;
    fopts.input_defaults["rst_n"] = 1;
    fopts.stimulus.push_back(CosimStimulus("i_fault", 2e-5, 3e-5, 1));
    CosimResult fsm;
    bool ok_fsm = vt_cosim_run_builtin(
        src_path("hdl/fault_latch.v"),
        std::map<std::string, double>(), 100e3, fopts.t_stop, fopts, fsm, err);
    CHECK(ok_fsm);
    if (ok_fsm) {
        CHECK(fsm.signals.size() == 1);
        if (fsm.signals.size() == 1 && fsm.signals[0].levels.size() == 11) {
            const std::vector<int>& lv = fsm.signals[0].levels;
            CHECK(fsm.signals[0].name == "shutdown");
            CHECK(lv[0] == 0);
            CHECK(lv[1] == 0);
            CHECK(lv[2] == 0);
            CHECK(lv[3] == 1);
            CHECK(lv[10] == 1);
            for (size_t k = 4; k < lv.size(); k++) {
                CHECK(lv[k] == 1);
            }
        }
    }

    /* ---- 4. iverilog parity when the tools are on PATH ---- */
    std::string tool_path;
    std::string tool_err;
    bool have_iv = vt_cosim_find_tool("iverilog", tool_path, tool_err) &&
                   vt_cosim_find_tool("vvp", tool_path, tool_err);
    if (have_iv) {
        CosimResult pwm_iv;
        bool ok_pwm_iv =
            vt_cosim_run(src_path("hdl/pwm_controller.v"), pwm_info, params,
                         100e3, opts.t_stop, opts, pwm_iv, err);
        CHECK(ok_pwm_iv);
        if (ok_pwm_iv) {
            CHECK(pwm_iv.from_iverilog);
            CHECK(pwm_iv.times.size() == pwm.times.size());
            if (ok_pwm) {
                CHECK(compare_signals(pwm, pwm_iv) == 0);
            }
        }
        CosimResult fsm_iv;
        bool ok_fsm_iv = vt_cosim_run_iverilog(
            src_path("hdl/fault_latch.v"), latch_info,
            std::map<std::string, double>(), 100e3, fopts.t_stop, fopts, fsm_iv,
            err);
        CHECK(ok_fsm_iv);
        if (ok_fsm_iv && ok_fsm) {
            CHECK(compare_signals(fsm, fsm_iv) == 0);
        }
    } else {
        std::printf(
            "note: iverilog/vvp not on PATH, external parity checks skipped\n");
    }

    /* ---- 5. VCD export and round trip ---- */
    if (ok_pwm) {
        std::string vcd_path = "out/fwgen_demo/test_pwm.vcd";
        std::string werr;
        CHECK(vt_cosim_write_vcd(pwm, vcd_path, werr));
        CHECK(file_exists(vcd_path));
        std::string vcd = read_file(vcd_path);
        CHECK(vcd.find("$enddefinitions") != std::string::npos);
        CHECK(vcd.find("$var wire 1 ! pwm_hi $end") != std::string::npos);
        CHECK(vcd.find("$var wire 1 \" pwm_lo $end") != std::string::npos);
        /* edge times in ns: hi rises at the first posedge (10 us), hi
           falls after 46 high cycles (470 us), lo rises at cycle 55 */
        CHECK(vcd.find("#10000\r") != std::string::npos ||
              vcd.find("#10000\n") != std::string::npos);
        CHECK(vcd.find("#470000") != std::string::npos);
        CHECK(vcd.find("#550000") != std::string::npos);
        CHECK(vcd.find("1!") != std::string::npos);
        std::vector<std::string> names;
        names.push_back("pwm_hi");
        names.push_back("pwm_lo");
        CosimResult back;
        bool ok_back = vt_cosim_read_vcd(vcd_path, 100e3, opts.t_stop, names,
                                         back, err);
        CHECK(ok_back);
        if (ok_back) {
            CHECK(compare_signals(pwm, back) == 0);
        }
    }

    /* ---- 6. .vtc pipeline: verilog block to analog transient ---- */
    std::string vtc =
        "circuit \"pwm_test\" {\n"
        "    power VCC = 5.0V\n"
        "    C1 = 100n\n"
        "    verilog pwm_drv \"" +
        src_path("hdl/pwm_controller.v") +
        "\" {\n"
        "        param DUTY = 50\n"
        "        clock 100kHz\n"
        "        out pwm_hi -> pwm_node { vhigh: 5.0V, vlow: 0.0V, rout: "
        "50ohm }\n"
        "    }\n"
        "    pwm_node -- C1 -- GND\n"
        "}\n";
    ParseResult parsed;
    CHECK(vt_parse(vtc, parsed));
    PartsDb db;
    Netlist nl;
    CHECK(vt_build_netlist(parsed, db, nl));
    CHECK(parsed.circuit.verilogs.size() == 1);
    if (parsed.circuit.verilogs.size() == 1 && nl.has_gnd) {
        const VerilogBlock& vb = parsed.circuit.verilogs[0];
        std::map<std::string, double> vb_params;
        for (size_t i = 0; i < vb.params.size(); i++) {
            vb_params[vb.params[i].name] = vb.params[i].value;
        }
        CosimOptions vopts;
        vopts.t_stop = 2e-3;
        vopts.input_defaults["rst_n"] = 1;
        CosimResult vres;
        bool ok_v = vt_cosim_run_builtin(vb.file, vb_params, vb.clock_hz,
                                         vopts.t_stop, vopts, vres, err);
        CHECK(ok_v);
        if (ok_v) {
            CosimAnalog ana;
            bool ok_a = vt_cosim_build_analog(nl, parsed.circuit.verilogs,
                                              vres, ana, err);
            CHECK(ok_a);
            if (ok_a) {
                CHECK(ana.thev.size() == 1);
                CosimDriver drv;
                drv.ana = &ana;
                drv.res = &vres;
                vt_mna_set_step_hook(ana.s, vt_cosim_step_hook, &drv);
                double t0 = 0.0;
                double t1 = 2e-3;
                double dt = 5e-6;
                int nc = vt_mna_node_count(ana.s);
                int nsteps = (int)((t1 - t0) / dt);
                std::vector<double> t_arr((size_t)nsteps + 1);
                std::vector<double> v_arr((size_t)(nsteps + 1) * (size_t)nc);
                int rc = vt_mna_transient(ana.s, t0, t1, dt, t_arr.data(),
                                          v_arr.data());
                CHECK(rc == nsteps);
                if (rc == nsteps && nc > 0) {
                    int node = -1;
                    std::map<std::string, int>::const_iterator it =
                        ana.net_node.find("pwm_node");
                    if (it != ana.net_node.end()) {
                        node = it->second;
                    }
                    CHECK(node > 0);
                    if (node > 0) {
                        double vmin = 1e9;
                        double vmax = -1e9;
                        for (int k = 0; k <= nsteps; k++) {
                            double v = v_arr[(size_t)k * (size_t)nc +
                                             (size_t)node];
                            if (v < vmin) {
                                vmin = v;
                            }
                            if (v > vmax) {
                                vmax = v;
                            }
                        }
                        /* the 460 us high phase fully charges the 5 us RC
                           and the 540 us low phase fully drains it */
                        CHECK(vmax > 4.5);
                        CHECK(vmin < 0.5);
                    }
                }
                vt_mna_free(ana.s);
                ana.s = NULL;
            }
        }
    }

    /* ---- 7. firmware and bench plan generation ---- */
    ParseResult fw_parsed;
    CHECK(vt_parse(kFwVtc, fw_parsed));
    PartsDb fw_db;
    Netlist fw_nl;
    CHECK(vt_build_netlist(fw_parsed, fw_db, fw_nl));
    if (fw_parsed.ok && fw_nl.comps.size() >= 3) {
        FwGenOptions fopt;
        fopt.project = fw_parsed.circuit.name;
        fopt.out_dir = "out/fwgen_demo/firmware";
        FwGenResult fout;
        bool ok_fw = vt_fw_generate(fw_parsed, fw_nl, fopt, fout, err);
        CHECK(ok_fw);
        if (ok_fw) {
            std::string pins = read_file(fout.pins_h_path);
            std::string post_h = read_file(fout.post_h_path);
            std::string post_c = read_file(fout.post_c_path);
            CHECK(pins.find("#define VCC_5V_MV 5000") != std::string::npos);
            CHECK(pins.find("#define VCC_3V3_MV 3300") != std::string::npos);
            CHECK(pins.find("#define ADC_SENSE_TOP_OHM 20000") !=
                  std::string::npos);
            CHECK(pins.find("#define ADC_SENSE_SCALE_Q16 21845") !=
                  std::string::npos);
            CHECK(post_h.find("POST_FAIL_RAIL_3V3 0x1") != std::string::npos);
            CHECK(post_h.find("POST_FAIL_ADC_BIAS 0x2") != std::string::npos);
            CHECK(post_c.find("post_check_window(vcc_3v3, 3300, 99)") !=
                  std::string::npos);
            CHECK(post_c.find("post_check_window(adc_sense, 1667, 33)") !=
                  std::string::npos);
            int rc =
                compile_c99(fout.post_c_path, "out/fwgen_demo/board_post.o");
            CHECK(rc == 0);
        }
        BenchGenResult bout;
        bool ok_b = vt_bench_generate(fw_parsed, fw_nl, "out/fwgen_demo",
                                      bout, err);
        CHECK(ok_b);
        if (ok_b) {
            std::string plan = read_file(bout.plan_path);
            CHECK(plan.find("\"project\": \"fwgen_demo\"") !=
                  std::string::npos);
            CHECK(plan.find("\"name\": \"TP1\"") != std::string::npos);
            CHECK(plan.find("\"name\": \"TP2\"") != std::string::npos);
            CHECK(plan.find("\"net\": \"adc_sense\"") != std::string::npos);
            CHECK(plan.find("\"x_mm\": 12.5") != std::string::npos);
            CHECK(plan.find("\"y_mm\": 8,") != std::string::npos);
            CHECK(plan.find("\"window_mv\": [3201, 3399]") !=
                  std::string::npos);
            CHECK(plan.find("\"window_mv\": [1634, 1700]") !=
                  std::string::npos);
            CHECK(plan.find("\"bring_up_order\": [\"VCC_5V\", \"VCC_3V3\", "
                            "\"adc_sense\"]") != std::string::npos);
        }
    }

    if (g_failures == 0) {
        std::printf("test_cosim_fwgen: all checks passed\n");
        return 0;
    }
    std::printf("test_cosim_fwgen: %d failures\n", g_failures);
    return 1;
}