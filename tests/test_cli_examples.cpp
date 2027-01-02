#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#ifndef _WIN32
#include <sys/wait.h>
#endif

#ifndef VT_SOURCE_DIR
#define VT_SOURCE_DIR "."
#endif

#ifndef VT_CLI_EXE
#define VT_CLI_EXE "vtrace"
#endif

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

static std::string read_file(const std::string& path) {
    std::ifstream in(path.c_str(), std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

static bool file_exists(const std::string& path) {
    std::ifstream in(path.c_str(), std::ios::binary);
    return in.good();
}

static std::string example_path(const char* name) {
    return std::string(VT_SOURCE_DIR) + "/examples/" + name;
}

struct RunResult {
    int code;
    std::string log;
};

/* Runs the CLI through a small wrapper script (cmd.exe quote handling of
   nested system() calls mangles inline redirections) and captures the
   combined output in a log file. */
static RunResult run_cli(const std::string& args) {
    RunResult r;
    r.code = -1;
    const std::string bat_path = "_cli_out/run.bat";
    const std::string log_path = "_cli_out/_run.log";
#ifdef _WIN32
    {
        std::ofstream bat(bat_path.c_str());
        bat << "@echo off\r\n\"" << VT_CLI_EXE << "\" " << args << " > "
            << log_path << " 2>&1\r\nexit /b %ERRORLEVEL%\r\n";
    }
    int raw = std::system("_cli_out\\run.bat");
    r.code = raw;
#else
    {
        std::ofstream bat(bat_path.c_str());
        bat << "#!/bin/sh\n\"" << VT_CLI_EXE << "\" " << args << " > "
            << log_path << " 2>&1\nexit $?\n";
    }
    int raw = std::system("sh _cli_out/run.bat");
    r.code = (WIFEXITED(raw)) ? WEXITSTATUS(raw) : -1;
#endif
    r.log = read_file(log_path);
    return r;
}

struct Csv {
    std::vector<std::string> header;
    std::vector<std::vector<double>> rows;

    int col(const std::string& name) const {
        for (size_t i = 0; i < header.size(); i++) {
            if (header[i] == name) {
                return (int)i;
            }
        }
        return -1;
    }
};

static void split_fields(const std::string& line,
                         std::vector<std::string>& out) {
    size_t start = 0;
    out.clear();
    for (size_t i = 0; i <= line.size(); i++) {
        if (i == line.size() || line[i] == ',') {
            out.push_back(line.substr(start, i - start));
            start = i + 1;
        }
    }
}

static Csv read_csv(const std::string& path) {
    Csv c;
    std::ifstream in(path.c_str());
    std::string line;
    std::vector<std::string> fields;
    if (!std::getline(in, line)) {
        return c;
    }
    if (!line.empty() && line.back() == '\r') {
        line.pop_back();
    }
    split_fields(line, fields);
    c.header = fields;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty()) {
            continue;
        }
        split_fields(line, fields);
        std::vector<double> row;
        for (size_t i = 0; i < fields.size(); i++) {
            row.push_back(std::strtod(fields[i].c_str(), NULL));
        }
        c.rows.push_back(row);
    }
    return c;
}

static double column_max(const Csv& c, int col) {
    double mx = -1e300;
    for (size_t i = 0; i < c.rows.size(); i++) {
        if (c.rows[i].size() > (size_t)col && c.rows[i][col] > mx) {
            mx = c.rows[i][col];
        }
    }
    return mx;
}

static double column_min(const Csv& c, int col) {
    double mn = 1e300;
    for (size_t i = 0; i < c.rows.size(); i++) {
        if (c.rows[i].size() > (size_t)col && c.rows[i][col] < mn) {
            mn = c.rows[i][col];
        }
    }
    return mn;
}

static void test_example_01() {
    const std::string out = "_cli_out";
    RunResult r = run_cli("build \"" + example_path("01_rc_divider.vtc") +
                          "\" --out \"" + out + "\"");
    CHECK(r.code == 0);
    CHECK(r.log.find("build: ok") != std::string::npos);
    CHECK(r.log.find("1 passed, 0 failed") != std::string::npos);
    const std::string base = out + "/01_rc_divider/";

    /* AC: DC gain of 20k/(10k+20k) and -3 dB corner at 238.732 Hz */
    Csv ac = read_csv(base + "sim_ac.csv");
    int ci = ac.col("vout_mag_db");
    CHECK(ci >= 0);
    CHECK(ac.rows.size() == 60);
    if (ci >= 0 && !ac.rows.empty()) {
        double dc_db = ac.rows[0][ci];
        CHECK_NEAR(dc_db, 20.0 * std::log10(2.0 / 3.0), 0.02);
        double target = dc_db - 3.0103;
        double fc = 0.0;
        for (size_t i = 1; i < ac.rows.size(); i++) {
            if (ac.rows[i][ci] <= target) {
                double f0 = ac.rows[i - 1][0], f1 = ac.rows[i][0];
                double g0 = ac.rows[i - 1][ci], g1 = ac.rows[i][ci];
                double t = (target - g0) / (g1 - g0);
                fc = f0 * std::pow(f1 / f0, t);
                break;
            }
        }
        CHECK_NEAR(fc, 238.732, 5.0);
    }

    /* transient settles at the divider output voltage */
    Csv tr = read_csv(base + "sim_tran.csv");
    int vi = tr.col("vout_v");
    CHECK(vi >= 0);
    if (vi >= 0 && !tr.rows.empty()) {
        CHECK_NEAR(tr.rows.front()[vi], 0.0, 1e-9);
        CHECK_NEAR(tr.rows.back()[vi], 3.3333, 0.01);
    }

    /* thermal grid: 30 x 20 cells, barely above ambient for 0.83 mW */
    Csv th = read_csv(base + "thermal_grid.csv");
    int ti = th.col("temp_c");
    CHECK(ti >= 0);
    CHECK(th.rows.size() == 600);
    if (ti >= 0) {
        double tmax = column_max(th, ti);
        CHECK(tmax > 25.0);
        CHECK(tmax < 26.0);
    }

    CHECK(file_exists(base + "pcb/01_rc_divider.kicad_pcb"));
    CHECK(file_exists(base + "pcb/01_rc_divider.kicad_sch"));
    CHECK(file_exists(base + "pcb/gerbers/F.Cu.gtl"));
    CHECK(file_exists(base + "pcb/gerbers/B.Cu.gbl"));
    CHECK(file_exists(base + "pcb/gerbers/Edge.Cuts.gm1"));
    CHECK(file_exists(base + "pcb/gerbers/F.SilkS.gto"));
    CHECK(file_exists(base + "pcb/gerbers/01_rc_divider.drl"));
    CHECK(file_exists(base + "pcb/bom.csv"));
    CHECK(file_exists(base + "pcb/cpl.csv"));
    CHECK(file_exists(base + "matlab/analyze_veritrace.m"));
    CHECK(file_exists(base + "matlab/verify_analytical.m"));
    CHECK(file_exists(base + "firmware/board_pins.h"));
    CHECK(file_exists(base + "firmware/board_post.h"));
    CHECK(file_exists(base + "firmware/board_post.c"));
    CHECK(file_exists(base + "bench_plan.json"));
}

static void test_example_02() {
    const std::string out = "_cli_out";
    RunResult r = run_cli("build \"" + example_path("02_pwm_mosfet_driver.vtc") +
                          "\" --out \"" + out + "\"");
    CHECK(r.code == 0);
    CHECK(r.log.find("build: ok") != std::string::npos);
    CHECK(r.log.find("2 passed, 0 failed") != std::string::npos);
    const std::string base = out + "/02_pwm_mosfet_driver/";

    /* co-simulation: the PWM high phase turns the MOSFET on and pulls the
       drain low; the low phase lets the load resistor pull it to 12 V */
    Csv mix = read_csv(base + "cosim_mixed.csv");
    int pi = mix.col("pwm_hi");
    int di = mix.col("drain_v");
    CHECK(pi >= 0);
    CHECK(di >= 0);
    if (pi >= 0 && di >= 0) {
        bool on_low = false, off_high = false;
        int toggles = 0, prev = -1;
        for (size_t i = 0; i < mix.rows.size(); i++) {
            int lvl = (int)llround(mix.rows[i][pi]);
            double vd = mix.rows[i][di];
            if (lvl == 1 && vd < 1.5) {
                on_low = true;
            }
            if (lvl == 0 && vd > 11.5) {
                off_high = true;
            }
            if (prev >= 0 && lvl != prev) {
                toggles++;
            }
            prev = lvl;
        }
        CHECK(on_low);
        CHECK(off_high);
        CHECK(toggles >= 3);
        CHECK(column_max(mix, di) > 11.9);
        CHECK(column_min(mix, di) < 1.0);
    }

    std::string vcd = read_file(base + "cosim.vcd");
    CHECK(vcd.find("$var") != std::string::npos);
    CHECK(vcd.find("$enddefinitions") != std::string::npos);

    /* 0.6 W in the 220 ohm load: hot spot but below the resistor rating
       derating limit, away from ambient */
    Csv th = read_csv(base + "thermal_grid.csv");
    int ti = th.col("temp_c");
    CHECK(ti >= 0);
    if (ti >= 0) {
        double tmax = column_max(th, ti);
        CHECK(tmax > 60.0);
        CHECK(tmax < 200.0);
    }
    CHECK(r.log.find("at R_L") != std::string::npos);
}

static void test_example_03() {
    const std::string out = "_cli_out";
    const std::string vtc = example_path("03_can_sensor_node.vtc");
    const std::string base = out + "/03_can_sensor_node/";

    /* the deliberate ADC overvoltage is reported as an ERC error */
    RunResult erc = run_cli("erc \"" + vtc + "\" --out \"" + out + "\"");
    CHECK(erc.code == 1);
    CHECK(erc.log.find("overvoltage") != std::string::npos);
    CHECK(erc.log.find("adc_sense") != std::string::npos);
    CHECK(erc.log.find("U2.ADC0") != std::string::npos);
    CHECK(erc.log.find("1 error(s)") != std::string::npos);

    RunResult rt = run_cli("route \"" + vtc + "\" --out \"" + out + "\"");
    CHECK(rt.code == 0);
    CHECK(rt.log.find("7/7 nets routed") != std::string::npos);

    RunResult si = run_cli("si \"" + vtc + "\" --out \"" + out + "\"");
    CHECK(si.code == 0);
    CHECK(si.log.find("0 clearance") != std::string::npos);
    CHECK(si.log.find("plane_split") != std::string::npos);
    CHECK(si.log.find("gnd_slot") != std::string::npos);
    CHECK(si.log.find("net adc_sense") != std::string::npos);
    CHECK(si.log.find("z0") != std::string::npos);

    RunResult ts = run_cli("test \"" + vtc + "\" --out \"" + out + "\"");
    CHECK(ts.code == 0);
    CHECK(ts.log.find("2 passed, 0 failed") != std::string::npos);

    RunResult b = run_cli("build \"" + vtc + "\" --out \"" + out + "\"");
    CHECK(b.code == 0);
    CHECK(b.log.find("build: ok") != std::string::npos);
    CHECK(b.log.find("1 error(s)") != std::string::npos);

    /* analog: LDO output, divider node and PWM-driven LED load */
    Csv tr = read_csv(base + "sim_tran.csv");
    int ai = tr.col("adc_sense_v");
    int ri = tr.col("VCC_3V3_v");
    int pi = tr.col("U2_PWM0_v");
    int li = tr.col("D1_A_v");
    CHECK(ai >= 0);
    CHECK(ri >= 0);
    CHECK(pi >= 0);
    CHECK(li >= 0);
    if (ai >= 0 && ri >= 0 && !tr.rows.empty()) {
        CHECK_NEAR(tr.rows.front()[ai], 5.0 * 20.0 / 30.0, 0.005);
        CHECK_NEAR(tr.rows.front()[ri], 3.3, 0.005);
    }
    if (pi >= 0 && li >= 0) {
        double pmax = column_max(tr, pi);
        double lmax = column_max(tr, li);
        /* 3.3 V source behind 50 ohm into 220 ohm + red LED: about 3.0 V
           at the pin and a 1.8 V forward drop across the LED */
        CHECK(pmax > 2.5);
        CHECK(pmax < 3.3);
        CHECK(lmax > 1.5);
        CHECK(lmax < 2.2);
    }

    Csv ac = read_csv(base + "sim_ac.csv");
    int sa = ac.col("adc_sense_mag_db");
    CHECK(sa >= 0);
    if (sa >= 0 && !ac.rows.empty()) {
        /* 1 V on VCC_5V through R1/R2: 20k/30k = 2/3 */
        CHECK_NEAR(ac.rows[0][sa], 20.0 * std::log10(2.0 / 3.0), 0.05);
    }

    Csv mix = read_csv(base + "cosim_mixed.csv");
    int mi = mix.col("pwm_hi");
    CHECK(mi >= 0);
    if (mi >= 0) {
        double mx = column_max(mix, mi);
        double mn = column_min(mix, mi);
        CHECK_NEAR(mx, 1.0, 1e-9);
        CHECK_NEAR(mn, 0.0, 1e-9);
    }

    Csv th = read_csv(base + "thermal_grid.csv");
    int ti = th.col("temp_c");
    CHECK(ti >= 0);
    if (ti >= 0) {
        double tmax = column_max(th, ti);
        CHECK(tmax > 25.0);
        CHECK(tmax < 35.0);
    }

    CHECK(file_exists(base + "pcb/03_can_sensor_node.kicad_pcb"));
    CHECK(file_exists(base + "pcb/gerbers/F.Cu.gtl"));
    CHECK(file_exists(base + "pcb/gerbers/03_can_sensor_node.drl"));
    CHECK(file_exists(base + "firmware/board_pins.h"));
    CHECK(file_exists(base + "bench_plan.json"));
}

static void test_cli_usage() {
    RunResult help = run_cli("--help");
    CHECK(help.code == 0);
    CHECK(help.log.find("vtrace") != std::string::npos);
    CHECK(help.log.find("build") != std::string::npos);

    RunResult none = run_cli("");
    CHECK(none.code == 2);

    RunResult unknown = run_cli("frobnicate " +
                                example_path("01_rc_divider.vtc"));
    CHECK(unknown.code == 2);
    CHECK(unknown.log.find("unknown command") != std::string::npos);

    RunResult missing = run_cli("check no_such_design.vtc --out \"_cli_out\"");
    CHECK(missing.code == 1);
}

int main() {
    std::error_code ec;
    std::filesystem::remove_all("_cli_out", ec);
    std::filesystem::create_directories("_cli_out", ec);

    test_cli_usage();
    test_example_01();
    test_example_02();
    test_example_03();

    if (g_failures == 0) {
        std::printf("test_cli_examples: all checks passed\n");
        return 0;
    }
    std::printf("test_cli_examples: %d failures\n", g_failures);
    return 1;
}
