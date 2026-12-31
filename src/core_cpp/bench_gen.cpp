#include "bench_gen.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>

namespace vtrace {
namespace {

std::string json_escape(const std::string& s) {
    std::string out;
    for (size_t i = 0; i < s.size(); i++) {
        char c = s[i];
        if (c == '"') {
            out += "\\\"";
        } else if (c == '\\') {
            out += "\\\\";
        } else if (c == '\n') {
            out += "\\n";
        } else if (c == '\r') {
            out += "\\r";
        } else if (c == '\t') {
            out += "\\t";
        } else if ((unsigned char)c < 0x20) {
            char buf[8];
            std::snprintf(buf, sizeof(buf), "\\u%04x", (unsigned char)c);
            out += buf;
        } else {
            out += c;
        }
    }
    return out;
}

std::string format_json_num(double v) {
    std::ostringstream os;
    double r = std::llround(v);
    if (std::fabs(v - r) < 1e-9 && std::fabs(v) < 1e15) {
        os << (long long)r;
    } else {
        os << v;
    }
    return os.str();
}

double round_mm(double v) {
    return std::round(v * 1000.0) / 1000.0;
}

bool find_placement(const ParseResult& parsed, const std::string& ref,
                    double& x_mm, double& y_mm) {
    const BoardSpec& board = parsed.circuit.board;
    for (size_t i = 0; i < board.places.size(); i++) {
        if (board.places[i].ref == ref) {
            /* placements are stored in metres like all parser lengths */
            x_mm = board.places[i].x_mm * 1000.0;
            y_mm = board.places[i].y_mm * 1000.0;
            return true;
        }
    }
    return false;
}

/* First connected component (series passive or part pin) that has a
   board placement gives the test point position. */
bool locate_net(const ParseResult& parsed, const Netlist& nl,
                const std::string& net, double& x_mm, double& y_mm) {
    for (size_t i = 0; i < nl.comps.size(); i++) {
        const NetlistComp& comp = nl.comps[i];
        if (!comp.is_passive) {
            continue;
        }
        if (comp.net_a == net || comp.net_b == net) {
            if (find_placement(parsed, comp.ref, x_mm, y_mm)) {
                return true;
            }
        }
    }
    for (size_t i = 0; i < nl.pins.size(); i++) {
        if (nl.pins[i].net == net &&
            find_placement(parsed, nl.pins[i].ref, x_mm, y_mm)) {
            return true;
        }
    }
    return false;
}

struct TestPoint {
    std::string name;
    std::string net;
    std::string test;
    long expected_mv;
    long tol_mv;
    double x_mm;
    double y_mm;

    TestPoint() : expected_mv(0), tol_mv(0), x_mm(0.0), y_mm(0.0) {}
};

}  /* namespace */

bool vt_bench_generate(const ParseResult& parsed, const Netlist& nl,
                       const std::string& out_dir,
                       BenchGenResult& out, std::string& err) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::create_directories(out_dir, ec);
    if (ec) {
        err = "cannot create bench plan directory: " + ec.message();
        return false;
    }

    std::vector<TestPoint> tps;
    std::set<std::string> seen_nets;
    for (size_t t = 0; t < parsed.circuit.tests.size(); t++) {
        const TestSpec& test = parsed.circuit.tests[t];
        for (size_t c = 0; c < test.checks.size(); c++) {
            const TestCheck& chk = test.checks[c];
            if (seen_nets.count(chk.net)) {
                continue;
            }
            seen_nets.insert(chk.net);
            TestPoint tp;
            tp.name = "TP" + std::to_string(tps.size() + 1);
            tp.net = chk.net;
            tp.test = test.name;
            tp.expected_mv = (long)std::llround(chk.value * 1000.0);
            if (chk.tol_is_pct) {
                tp.tol_mv =
                    (long)std::llround(chk.value * 1000.0 * chk.tol);
            } else {
                tp.tol_mv = (long)std::llround(chk.tol * 1000.0);
            }
            double x = 0.0;
            double y = 0.0;
            if (!locate_net(parsed, nl, chk.net, x, y)) {
                if (parsed.circuit.board.has_size) {
                    x = parsed.circuit.board.size_w_m * 1000.0 / 2.0;
                    y = parsed.circuit.board.size_h_m * 1000.0 / 2.0;
                }
            }
            tp.x_mm = round_mm(x);
            tp.y_mm = round_mm(y);
            tps.push_back(tp);
        }
    }

    std::vector<std::string> bring_up;
    std::set<std::string> listed;
    for (size_t i = 0; i < parsed.circuit.powers.size(); i++) {
        const std::string& name = parsed.circuit.powers[i].name;
        if (!listed.count(name)) {
            listed.insert(name);
            bring_up.push_back(name);
        }
    }
    for (size_t i = 0; i < tps.size(); i++) {
        if (!listed.count(tps[i].net)) {
            listed.insert(tps[i].net);
            bring_up.push_back(tps[i].net);
        }
    }

    std::ostringstream js;
    js << "{\n";
    js << "  \"project\": \"" << json_escape(parsed.circuit.name) << "\",\n";
    if (parsed.circuit.board.has_size) {
        js << "  \"board\": {\n";
        js << "    \"width_mm\": "
           << format_json_num(parsed.circuit.board.size_w_m * 1000.0) << ",\n";
        js << "    \"height_mm\": "
           << format_json_num(parsed.circuit.board.size_h_m * 1000.0) << "\n";
        js << "  },\n";
    }
    js << "  \"bring_up_order\": [";
    for (size_t i = 0; i < bring_up.size(); i++) {
        if (i > 0) {
            js << ", ";
        }
        js << "\"" << json_escape(bring_up[i]) << "\"";
    }
    js << "],\n";
    js << "  \"test_points\": [";
    for (size_t i = 0; i < tps.size(); i++) {
        const TestPoint& tp = tps[i];
        js << (i == 0 ? "\n" : ",\n");
        js << "    {\n";
        js << "      \"name\": \"" << json_escape(tp.name) << "\",\n";
        js << "      \"net\": \"" << json_escape(tp.net) << "\",\n";
        js << "      \"test\": \"" << json_escape(tp.test) << "\",\n";
        js << "      \"x_mm\": " << format_json_num(tp.x_mm) << ",\n";
        js << "      \"y_mm\": " << format_json_num(tp.y_mm) << ",\n";
        js << "      \"expected_mv\": " << tp.expected_mv << ",\n";
        js << "      \"tol_mv\": " << tp.tol_mv << ",\n";
        js << "      \"window_mv\": [" << (tp.expected_mv - tp.tol_mv) << ", "
           << (tp.expected_mv + tp.tol_mv) << "]\n";
        js << "    }";
    }
    if (!tps.empty()) {
        js << "\n  ";
    }
    js << "]\n";
    js << "}\n";

    out.plan_path = (fs::path(out_dir) / "bench_plan.json").string();
    out.diags.clear();
    std::ofstream os(out.plan_path.c_str(), std::ios::binary);
    if (!os) {
        err = "cannot write bench plan: " + out.plan_path;
        return false;
    }
    os << js.str();
    if (!os) {
        err = "write failed: " + out.plan_path;
        return false;
    }
    return true;
}

}  /* namespace vtrace */