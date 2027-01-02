#include "bench_gen.hpp"
#include "cosim.hpp"
#include "erc.hpp"
#include "export.hpp"
#include "fw_gen.hpp"
#include "mna.h"
#include "netlist.hpp"
#include "parser.hpp"
#include "parts_db.hpp"
#include "pcb_model.hpp"
#include "router.hpp"
#include "si_xray.hpp"
#include "thermal.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace vtrace;

namespace {

const char* kUsage =
    "usage: vtrace <command> <design.vtc> [options]\n"
    "\n"
    "commands:\n"
    "  check       parse, build the netlist and the board model\n"
    "  erc         formal ERC using the simulated DC operating point\n"
    "  sim         run the simulate block (op, ac, tran) and write the CSV exports\n"
    "  cosim       run the verilog blocks, the coupled analog transient and VCD\n"
    "  test        evaluate the test blocks against the DC operating point\n"
    "  route       autoroute the board and report the routing result\n"
    "  si          route, then run the SI x-ray (DRC, plane splits, crosstalk, Z0)\n"
    "  gen-fw      generate firmware/board_pins.h, board_post.[ch] and bench_plan.json\n"
    "  gen-matlab  copy the MATLAB analysis scripts into the project folder\n"
    "  build       full pipeline: check, erc, sim, cosim, test, route, si,\n"
    "              export, firmware and bench plan\n"
    "\n"
    "options:\n"
    "  --out <dir>       output root directory (default: out)\n"
    "  --project <name>  project folder name (default: circuit name)\n"
    "  --matlab <dir>    folder holding analyze_veritrace.m and verify_analytical.m\n";

struct CliOptions {
    std::string command;
    std::string vtc_path;
    std::string out_root;
    std::string project;
    std::string matlab_dir;

    CliOptions() : out_root("out") {}
};

struct Design {
    CliOptions opt;
    std::string project;
    std::string out_dir;
    std::string matlab_dir;
    std::string vtc_dir;
    ParseResult parsed;
    PartsDb db;
    Netlist nl;
    PcbBoard board;
    bool has_board;

    Design() : has_board(false) {}
};

struct AnalogGuard {
    CosimAnalog* a;
    explicit AnalogGuard(CosimAnalog& ana) : a(&ana) {}
    ~AnalogGuard() {
        if (a->s) {
            vt_mna_free(a->s);
            a->s = NULL;
        }
    }
};

struct SimSummary {
    bool op_done;
    std::vector<std::string> op_nets;
    std::vector<double> op_volts;
    bool ac_done;
    int ac_points;
    std::string ac_path;
    bool tran_done;
    int tran_steps;
    std::string tran_path;
    std::vector<std::string> tran_nets;
    std::vector<double> tran_min;
    std::vector<double> tran_max;
    bool cosim_done;
    std::string rtl_tool;
    std::vector<std::string> rtl_files;
    std::vector<int> signal_edges;
    std::string vcd_path;
    std::string mixed_path;
    bool thermal_done;
    double thermal_max_c;
    std::string thermal_hot_ref;
    std::string thermal_path;

    SimSummary()
        : op_done(false), ac_done(false), ac_points(0), tran_done(false),
          tran_steps(0), cosim_done(false), thermal_done(false),
          thermal_max_c(0.0) {}
};

bool file_exists(const std::string& path) {
    std::ifstream in(path.c_str(), std::ios::binary);
    return in.good();
}

bool read_file(const std::string& path, std::string& out) {
    std::ifstream in(path.c_str(), std::ios::binary);
    if (!in) {
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    out = ss.str();
    return true;
}

bool write_file(const std::string& path, const std::string& data) {
    std::ofstream os(path.c_str(), std::ios::binary);
    if (!os) {
        return false;
    }
    os.write(data.data(), (std::streamsize)data.size());
    return os.good();
}

std::string path_dir(const std::string& path) {
    return std::filesystem::path(path).parent_path().string();
}

std::string sanitize(const std::string& name) {
    std::string out;
    for (size_t i = 0; i < name.size(); i++) {
        unsigned char c = (unsigned char)name[i];
        out.push_back((std::isalnum(c) || c == '_') ? (char)c : '_');
    }
    return out;
}

std::string fmt_num(double v, int prec) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
    return std::string(buf);
}

/* Sub-picovolt solver residues are printed as a clean zero. */
double snap_zero(double v) {
    return (std::fabs(v) < 1e-12) ? 0.0 : v;
}

/* Resolves a file referenced by the .vtc (verilog source, include style
   path): as given, next to the .vtc, then one level above the .vtc. */
bool resolve_input(const std::string& rel, const std::string& vtc_dir,
                   std::string& out) {
    if (file_exists(rel)) {
        out = rel;
        return true;
    }
    if (!vtc_dir.empty()) {
        std::string c1 = vtc_dir + "/" + rel;
        if (file_exists(c1)) {
            out = c1;
            return true;
        }
        std::string c2 = vtc_dir + "/../" + rel;
        if (file_exists(c2)) {
            out = c2;
            return true;
        }
    }
    return false;
}

void print_parse_diagnostics(const std::string& path,
                             const std::vector<Diagnostic>& diags) {
    for (size_t i = 0; i < diags.size(); i++) {
        std::fprintf(stderr, "%s:%d:%d: %s\n", path.c_str(), diags[i].line,
                     diags[i].col, diags[i].message.c_str());
    }
}

bool prepare_design(const CliOptions& opt, Design& d) {
    d.opt = opt;
    d.vtc_dir = path_dir(opt.vtc_path);
    std::string source;
    if (!read_file(opt.vtc_path, source)) {
        std::fprintf(stderr, "vtrace: cannot read %s\n", opt.vtc_path.c_str());
        return false;
    }
    if (!vt_parse(source, d.parsed)) {
        print_parse_diagnostics(opt.vtc_path, d.parsed.diagnostics);
        std::fprintf(stderr, "vtrace: parse failed for %s\n",
                     opt.vtc_path.c_str());
        return false;
    }
    vt_build_netlist(d.parsed, d.db, d.nl);
    if (!d.nl.diags.empty()) {
        for (size_t i = 0; i < d.nl.diags.size(); i++) {
            std::fprintf(stderr, "%s: %s\n", opt.vtc_path.c_str(),
                         d.nl.diags[i].c_str());
        }
        std::fprintf(stderr, "vtrace: netlist build failed\n");
        return false;
    }
    d.project = opt.project.empty() ? d.parsed.circuit.name : opt.project;
    if (d.project.empty()) {
        d.project = std::filesystem::path(opt.vtc_path).stem().string();
    }
    d.out_dir = opt.out_root + "/" + d.project;
    d.matlab_dir = opt.matlab_dir;
    if (d.matlab_dir.empty()) {
        std::vector<std::string> cands;
        cands.push_back("matlab");
        if (!d.vtc_dir.empty()) {
            cands.push_back(d.vtc_dir + "/matlab");
            cands.push_back(d.vtc_dir + "/../matlab");
        }
        for (size_t i = 0; i < cands.size(); i++) {
            if (file_exists(cands[i] + "/analyze_veritrace.m")) {
                d.matlab_dir = cands[i];
                break;
            }
        }
    }
    if (d.parsed.circuit.board.has_size) {
        std::string err;
        if (!vt_build_pcb(d.parsed, d.nl, d.db, d.board, err)) {
            std::fprintf(stderr, "vtrace: board build failed: %s\n",
                         err.c_str());
            return false;
        }
        d.has_board = true;
    }
    return true;
}

bool dc_operating_point(vt_mna* s, std::vector<double>& v, std::string& err) {
    int nc = vt_mna_node_count(s);
    v.assign((size_t)(nc > 0 ? nc : 1), 0.0);
    int iters = 0;
    if (vt_mna_dc_op(s, v.data(), &iters) != 0) {
        err = "DC operating point did not converge";
        return false;
    }
    return true;
}

/* Dissipation [W] of element idx at node voltage vector v through its
   terminal current; false when the element has no evaluated current. */
bool elem_power(const vt_mna* s, int idx, const double* v, double& watts) {
    const vt_mna_elem* e = vt_mna_elem_at(s, idx);
    if (!e) {
        return false;
    }
    if (e->kind == VT_MNA_C || e->kind == VT_MNA_L) {
        return false;
    }
    double cur = 0.0;
    if (vt_mna_elem_current(s, idx, v, &cur) != 0) {
        return false;
    }
    watts = (v[e->n_p] - v[e->n_m]) * cur;
    if (watts < 0.0) {
        watts = 0.0;
    }
    return true;
}

void collect_erc_context(const Design& d, const CosimAnalog& ana,
                         const std::vector<double>& v, ErcContext& ctx) {
    for (size_t i = 0; i < d.nl.nets.size(); i++) {
        const std::string& net = d.nl.nets[i];
        std::map<std::string, int>::const_iterator it = ana.net_node.find(net);
        if (it != ana.net_node.end() && it->second > 0 &&
            it->second < (int)v.size()) {
            ctx.net_voltage[net] = v[(size_t)it->second];
        }
    }
    for (std::map<std::string, int>::const_iterator it = ana.comp_elem.begin();
         it != ana.comp_elem.end(); ++it) {
        int idx = it->second;
        const vt_mna_elem* e = vt_mna_elem_at(ana.s, idx);
        if (!e) {
            continue;
        }
        double cur = 0.0;
        if (vt_mna_elem_current(ana.s, idx, v.data(), &cur) != 0) {
            continue;
        }
        double p = (v[(size_t)e->n_p] - v[(size_t)e->n_m]) * cur;
        if (p < 0.0) {
            p = 0.0;
        }
        ctx.component_power_w[it->first] = p;
        double milli = std::fabs(cur) * 1000.0;
        if (e->kind == VT_MNA_LED || e->kind == VT_MNA_DIODE) {
            ctx.pin_current_ma[it->first + ".A"] = milli;
            ctx.pin_current_ma[it->first + ".K"] = milli;
        } else if (e->kind == VT_MNA_NMOS) {
            ctx.pin_current_ma[it->first + ".D"] = milli;
            ctx.pin_current_ma[it->first + ".S"] = milli;
            ctx.pin_current_ma[it->first + ".G"] = 0.0;
        }
    }
}

bool run_erc_analysis(const Design& d, bool print_lines, int& errors,
                      int& warnings, std::string& err) {
    errors = 0;
    warnings = 0;
    CosimAnalog ana;
    AnalogGuard guard(ana);
    std::vector<VerilogBlock> none;
    CosimResult empty;
    if (!vt_cosim_build_analog(d.nl, none, empty, ana, err)) {
        return false;
    }
    ErcContext ctx;
    std::vector<double> v;
    if (vt_mna_node_count(ana.s) > 1) {
        if (dc_operating_point(ana.s, v, err)) {
            collect_erc_context(d, ana, v, ctx);
        } else {
            /* the rail voltages from the netlist still feed the checks */
            err.clear();
        }
    }
    std::vector<ErcDiagnostic> diags;
    vt_run_erc(d.nl, d.db, ctx, diags);
    for (size_t i = 0; i < diags.size(); i++) {
        const ErcDiagnostic& diag = diags[i];
        bool is_error = diag.severity == ErcSeverity::Error;
        if (is_error) {
            errors++;
        } else {
            warnings++;
        }
        if (!print_lines) {
            continue;
        }
        const char* sev = is_error ? "error" : "warning";
        if (diag.line > 0) {
            std::printf("  line %d: %s [%s] %s\n", diag.line, sev,
                        diag.rule.c_str(), diag.message.c_str());
        } else {
            std::printf("  %s [%s] %s\n", sev, diag.rule.c_str(),
                        diag.message.c_str());
        }
        if (!diag.datasheet_ref.empty()) {
            std::printf("      datasheet: %s\n", diag.datasheet_ref.c_str());
        }
    }
    return true;
}

bool evaluate_tests(const Design& d, bool print_lines, int& passed,
                    int& failed, std::string& err) {
    passed = 0;
    failed = 0;
    if (d.parsed.circuit.tests.empty()) {
        return true;
    }
    CosimAnalog ana;
    AnalogGuard guard(ana);
    std::vector<VerilogBlock> none;
    CosimResult empty;
    if (!vt_cosim_build_analog(d.nl, none, empty, ana, err)) {
        return false;
    }
    std::vector<double> v;
    if (!dc_operating_point(ana.s, v, err)) {
        return false;
    }
    for (size_t ti = 0; ti < d.parsed.circuit.tests.size(); ti++) {
        const TestSpec& test = d.parsed.circuit.tests[ti];
        for (size_t ci = 0; ci < test.checks.size(); ci++) {
            const TestCheck& chk = test.checks[ci];
            std::map<std::string, int>::const_iterator it =
                ana.net_node.find(chk.net);
            double measured = 0.0;
            bool known = it != ana.net_node.end() &&
                         it->second >= 0 && it->second < (int)v.size();
            if (known) {
                measured = v[(size_t)it->second];
            }
            double allowed =
                chk.tol_is_pct ? std::fabs(chk.value) * chk.tol : chk.tol;
            bool ok = known && std::fabs(measured - chk.value) <= allowed;
            if (ok) {
                passed++;
            } else {
                failed++;
            }
            if (print_lines) {
                std::string tol_text =
                    chk.tol_is_pct
                        ? fmt_num(chk.tol * 100.0, 3) + "%"
                        : fmt_num(chk.tol, 4) + " V";
                if (known) {
                    std::printf("  %s %s: %s = %s V (expected %s V +- %s)\n",
                                ok ? "PASS" : "FAIL", test.name.c_str(),
                                chk.net.c_str(), fmt_num(measured, 4).c_str(),
                                fmt_num(chk.value, 4).c_str(), tol_text.c_str());
                } else {
                    std::printf("  FAIL %s: net %s is not in the circuit\n",
                                test.name.c_str(), chk.net.c_str());
                }
            }
        }
    }
    return true;
}

bool cosim_same_grid(const CosimResult& a, const CosimResult& b) {
    if (a.times.size() != b.times.size()) {
        return false;
    }
    for (size_t i = 0; i < a.times.size(); i++) {
        double tol = 1e-12 * (1.0 + std::fabs(a.times[i]));
        if (std::fabs(a.times[i] - b.times[i]) > tol) {
            return false;
        }
    }
    return true;
}

/* Appends the signals of add onto acc. Signals sampled on a different
   clock grid are resampled onto acc's grid (piecewise constant). */
void cosim_append(CosimResult& acc, const CosimResult& add) {
    if (acc.times.empty()) {
        acc.times = add.times;
        acc.from_iverilog = add.from_iverilog;
        for (size_t i = 0; i < add.signals.size(); i++) {
            acc.signals.push_back(add.signals[i]);
        }
        return;
    }
    for (size_t si = 0; si < add.signals.size(); si++) {
        CosimSignal sig;
        sig.name = add.signals[si].name;
        if (cosim_same_grid(acc, add)) {
            sig.levels = add.signals[si].levels;
        } else {
            sig.levels.resize(acc.times.size());
            for (size_t k = 0; k < acc.times.size(); k++) {
                sig.levels[k] =
                    vt_cosim_sample_level(add, (int)si, acc.times[k]);
            }
        }
        acc.signals.push_back(sig);
    }
}

bool is_reset_input(const std::string& name) {
    return name == "rst_n" || name == "rst" || name == "reset" ||
           name == "RESET" || name == "nrst" || name == "reset_n";
}

/* Runs every verilog block of the design up to t_stop (40 cycles when the
   simulate block has no transient). */
bool run_rtl_blocks(const Design& d, double tran_t1, bool has_tran,
                    CosimResult& merged, std::string& tool,
                    std::vector<std::string>& files, std::string& err) {
    const std::vector<VerilogBlock>& blocks = d.parsed.circuit.verilogs;
    bool used_iverilog = true;
    for (size_t bi = 0; bi < blocks.size(); bi++) {
        const VerilogBlock& block = blocks[bi];
        std::string path;
        if (!resolve_input(block.file, d.vtc_dir, path)) {
            err = "verilog file not found: " + block.file;
            return false;
        }
        VlogModuleInfo info;
        if (!vt_cosim_parse_module(path, info, err)) {
            return false;
        }
        if (!block.has_clock || !(block.clock_hz > 0.0)) {
            err = "verilog block " + block.name + " needs a positive clock";
            return false;
        }
        double t_stop = has_tran ? tran_t1 : 40.0 / block.clock_hz;
        CosimOptions copts;
        copts.t_stop = t_stop;
        for (size_t pi = 0; pi < info.ports.size(); pi++) {
            const VlogModuleInfo::Port& port = info.ports[pi];
            if (!port.is_input) {
                continue;
            }
            copts.input_defaults[port.name] = is_reset_input(port.name) ? 1 : 0;
        }
        std::map<std::string, double> params;
        for (size_t pi = 0; pi < block.params.size(); pi++) {
            params[block.params[pi].name] = block.params[pi].value;
        }
        CosimResult block_res;
        if (!vt_cosim_run(path, info, params, block.clock_hz, t_stop, copts,
                          block_res, err)) {
            return false;
        }
        if (!block_res.from_iverilog) {
            used_iverilog = false;
        }
        cosim_append(merged, block_res);
        files.push_back(path);
    }
    tool = used_iverilog ? "iverilog+vvp" : "builtin evaluator";
    return true;
}

/* Runs the simulate block of the design: DC operating point, AC sweep,
   transient (with the RTL waveforms coupled into the Thevenin sources when
   verilog blocks exist), thermal solve and every file export. */
bool simulate_design(const Design& d, SimSummary& sum, std::string& err) {
    const SimSpec& sim = d.parsed.circuit.sim;
    const std::vector<VerilogBlock>& blocks = d.parsed.circuit.verilogs;

    CosimResult rtl_res;
    if (!blocks.empty()) {
        if (!run_rtl_blocks(d, sim.tran_t1, sim.has_tran, rtl_res,
                            sum.rtl_tool, sum.rtl_files, err)) {
            return false;
        }
        sum.cosim_done = true;
        for (size_t si = 0; si < rtl_res.signals.size(); si++) {
            const std::vector<int>& lv = rtl_res.signals[si].levels;
            int edges = 0;
            for (size_t k = 1; k < lv.size(); k++) {
                if (lv[k] != lv[k - 1]) {
                    edges++;
                }
            }
            sum.signal_edges.push_back(edges);
        }
    }

    CosimAnalog ana;
    AnalogGuard guard(ana);
    if (!vt_cosim_build_analog(d.nl, blocks, rtl_res, ana, err)) {
        return false;
    }
    CosimDriver drv;
    drv.ana = &ana;
    drv.res = &rtl_res;
    if (!blocks.empty()) {
        vt_mna_set_step_hook(ana.s, vt_cosim_step_hook, &drv);
    }

    int nc = vt_mna_node_count(ana.s);
    std::vector<int> export_nodes;
    std::vector<std::string> export_nets;
    for (size_t i = 0; i < d.nl.nets.size(); i++) {
        std::map<std::string, int>::const_iterator it =
            ana.net_node.find(d.nl.nets[i]);
        if (it != ana.net_node.end()) {
            export_nets.push_back(d.nl.nets[i]);
            export_nodes.push_back(it->second);
        }
    }

    std::error_code ec;
    if (!blocks.empty() || sim.has_ac || sim.has_tran) {
        std::filesystem::create_directories(d.out_dir, ec);
    }

    /* DC operating point */
    std::vector<double> op_v;
    if (!dc_operating_point(ana.s, op_v, err)) {
        return false;
    }
    sum.op_done = true;
    for (size_t k = 0; k < export_nets.size(); k++) {
        sum.op_nets.push_back(export_nets[k]);
        sum.op_volts.push_back(op_v[(size_t)export_nodes[k]]);
    }

    /* AC sweep: the first declared power rail is excited with 1 V. */
    if (sim.has_ac) {
        if (sim.ac_points <= 0 || !(sim.ac_f0 > 0.0) ||
            !(sim.ac_f1 >= sim.ac_f0)) {
            err = "ac sweep needs positive frequencies and points";
            return false;
        }
        /* excite the first declared power rail that carries an ideal
           source (an LDO-driven rail is held by its own model) */
        int excite = -1;
        std::string rail;
        for (size_t pi = 0; pi < d.parsed.circuit.powers.size(); pi++) {
            std::map<std::string, int>::const_iterator rit =
                ana.rail_elem.find(d.parsed.circuit.powers[pi].name);
            if (rit != ana.rail_elem.end()) {
                excite = rit->second;
                rail = d.parsed.circuit.powers[pi].name;
                break;
            }
        }
        if (excite < 0) {
            err = "ac sweep requires a declared power rail with a source";
            return false;
        }
        if (vt_mna_set_elem_ac(ana.s, excite, 1.0, 0.0) != 0) {
            err = "ac sweep: cannot excite rail " + rail;
            return false;
        }
        int npts = sim.ac_points;
        std::vector<double> freqs((size_t)npts);
        std::vector<double> mag((size_t)npts * (size_t)nc);
        std::vector<double> pha((size_t)npts * (size_t)nc);
        if (vt_mna_ac_sweep(ana.s, sim.ac_f0, sim.ac_f1, npts, freqs.data(),
                            mag.data(), pha.data()) != 0) {
            err = "AC sweep failed";
            return false;
        }
        size_t nn = export_nets.size();
        std::vector<double> mag_cols((size_t)npts * nn);
        std::vector<double> pha_cols((size_t)npts * nn);
        for (int f = 0; f < npts; f++) {
            for (size_t k = 0; k < nn; k++) {
                size_t src =
                    (size_t)f * (size_t)nc + (size_t)export_nodes[k];
                mag_cols[(size_t)f * nn + k] = mag[src];
                pha_cols[(size_t)f * nn + k] = pha[src];
            }
        }
        sum.ac_path = d.out_dir + "/sim_ac.csv";
        if (!vt_export_sim_ac_csv(sum.ac_path, freqs, export_nets, mag_cols,
                                  pha_cols, err)) {
            return false;
        }
        sum.ac_done = true;
        sum.ac_points = npts;
    }

    /* Transient with trapezoidal companion models */
    std::vector<double> tran_t;
    std::vector<double> tran_v;
    if (sim.has_tran) {
        double t0 = sim.tran_t0;
        double t1 = sim.tran_t1;
        double dt = sim.tran_step;
        if (!(t1 > t0) || !(dt > 0.0)) {
            err = "transient needs t1 > t0 and step > 0";
            return false;
        }
        int nsteps = (int)std::ceil((t1 - t0) / dt - 1e-9);
        if (nsteps < 1) {
            err = "transient window shorter than one step";
            return false;
        }
        tran_t.assign((size_t)nsteps + 1, 0.0);
        tran_v.assign((size_t)(nsteps + 1) * (size_t)nc, 0.0);
        int rc = vt_mna_transient(ana.s, t0, t1, dt, tran_t.data(),
                                  tran_v.data());
        if (rc != nsteps) {
            err = "transient analysis did not converge";
            return false;
        }
        size_t nn = export_nets.size();
        std::vector<double> volts((size_t)(nsteps + 1) * nn, 0.0);
        sum.tran_nets = export_nets;
        sum.tran_min.assign(nn, 0.0);
        sum.tran_max.assign(nn, 0.0);
        for (int s = 0; s <= nsteps; s++) {
            for (size_t k = 0; k < nn; k++) {
                double val =
                    tran_v[(size_t)s * (size_t)nc + (size_t)export_nodes[k]];
                val = snap_zero(val);
                volts[(size_t)s * nn + k] = val;
                if (s == 0 || val < sum.tran_min[k]) {
                    sum.tran_min[k] = val;
                }
                if (s == 0 || val > sum.tran_max[k]) {
                    sum.tran_max[k] = val;
                }
            }
        }
        sum.tran_path = d.out_dir + "/sim_tran.csv";
        if (!vt_export_sim_tran_csv(sum.tran_path, tran_t, export_nets, volts,
                                    err)) {
            return false;
        }
        sum.tran_done = true;
        sum.tran_steps = nsteps;
    }

    /* Cosim exports: VCD waveform and the mixed analog/digital CSV */
    if (!blocks.empty()) {
        sum.vcd_path = d.out_dir + "/cosim.vcd";
        if (!vt_cosim_write_vcd(rtl_res, sum.vcd_path, err)) {
            return false;
        }
        std::vector<double> mt;
        if (sum.tran_done) {
            mt = tran_t;
        } else {
            mt = rtl_res.times;
        }
        std::ostringstream os;
        os << "time_s";
        for (size_t si = 0; si < rtl_res.signals.size(); si++) {
            os << "," << sanitize(rtl_res.signals[si].name);
        }
        for (size_t k = 0; k < export_nets.size(); k++) {
            os << "," << sanitize(export_nets[k]) << "_v";
        }
        os << "\n";
        size_t nn = export_nets.size();
        for (size_t ti = 0; ti < mt.size(); ti++) {
            os << fmt_num(mt[ti], 9);
            for (size_t si = 0; si < rtl_res.signals.size(); si++) {
                os << "," << vt_cosim_sample_level(rtl_res, (int)si, mt[ti]);
            }
            for (size_t k = 0; k < nn; k++) {
                double val = 0.0;
                if (sum.tran_done) {
                    val = tran_v[ti * (size_t)nc + (size_t)export_nodes[k]];
                } else {
                    val = op_v[(size_t)export_nodes[k]];
                }
                val = snap_zero(val);
                char buf[64];
                std::snprintf(buf, sizeof(buf), ",%.9g", val);
                os << buf;
            }
            os << "\n";
        }
        sum.mixed_path = d.out_dir + "/cosim_mixed.csv";
        if (!write_file(sum.mixed_path, os.str())) {
            std::fprintf(stderr, "vtrace: cannot write %s\n",
                         sum.mixed_path.c_str());
            return false;
        }
    }

    /* Thermal field from the simulated component dissipation */
    if (d.has_board && d.board.w_m > 0.0 && d.board.h_m > 0.0) {
        std::map<std::string, double> power;
        for (std::map<std::string, int>::const_iterator it =
                 ana.comp_elem.begin();
             it != ana.comp_elem.end(); ++it) {
            int idx = it->second;
            const vt_mna_elem* e = vt_mna_elem_at(ana.s, idx);
            if (!e || e->kind == VT_MNA_C || e->kind == VT_MNA_L) {
                continue;
            }
            double p = 0.0;
            if (sum.tran_done) {
                double acc = 0.0;
                size_t nt = tran_t.size();
                for (size_t s = 0; s < nt; s++) {
                    const double* row = &tran_v[s * (size_t)nc];
                    double cur = 0.0;
                    if (vt_mna_elem_current(ana.s, idx, row, &cur) != 0) {
                        continue;
                    }
                    double pk = (row[e->n_p] - row[e->n_m]) * cur;
                    if (pk > 0.0) {
                        acc += pk;
                    }
                }
                p = acc / (double)nt;
            } else if (!elem_power(ana.s, idx, op_v.data(), p)) {
                continue;
            }
            power[it->first] = p;
        }
        int nx = (int)std::llround(d.board.w_m * 1000.0);
        int ny = (int)std::llround(d.board.h_m * 1000.0);
        if (nx >= 1 && ny >= 1) {
            double cell = 1e-3;
            vt_thermal* th = vt_thermal_new(nx, ny, cell);
            if (!th) {
                err = "thermal solver allocation failed";
                return false;
            }
            double thick =
                d.board.stackup.thickness_m > 0.0 ? d.board.stackup.thickness_m
                                                  : 1.6e-3;
            /* in-plane conductivity 4 W/(m K) is the usual effective value
               of a copper-poured board; 10 W/(m^2 K) natural convection */
            vt_thermal_set_env(th, 4.0, 10.0, 25.0, thick);
            double best_power = 0.0;
            for (std::map<std::string, double>::const_iterator it =
                     power.begin();
                 it != power.end(); ++it) {
                if (!(it->second > 0.0)) {
                    continue;
                }
                const PcbFootprint* fp =
                    vt_pcb_find_footprint(d.board, it->first);
                if (!fp || !fp->has_place) {
                    continue;
                }
                int ix = (int)std::floor(fp->x_m / cell);
                int iy = (int)std::floor(fp->y_m / cell);
                if (ix < 0) ix = 0;
                if (iy < 0) iy = 0;
                if (ix >= nx) ix = nx - 1;
                if (iy >= ny) iy = ny - 1;
                vt_thermal_add_power(th, ix, iy, it->second);
                if (it->second > best_power) {
                    best_power = it->second;
                    sum.thermal_hot_ref = it->first;
                }
            }
            int iters = 0;
            int trc = vt_thermal_solve(th, 1e-4, 400000, &iters);
            if (trc != 0) {
                vt_thermal_free(th);
                err = "thermal solve did not converge";
                return false;
            }
            ThermalField field;
            field.nx = nx;
            field.ny = ny;
            field.cell_m = cell;
            field.temp_c.resize((size_t)nx * (size_t)ny);
            for (int iy = 0; iy < ny; iy++) {
                for (int ix = 0; ix < nx; ix++) {
                    field.temp_c[(size_t)iy * (size_t)nx + (size_t)ix] =
                        vt_thermal_temp(th, ix, iy);
                }
            }
            sum.thermal_max_c = vt_thermal_max(th, NULL, NULL);
            vt_thermal_free(th);
            sum.thermal_path = d.out_dir + "/thermal_grid.csv";
            if (!vt_export_thermal_csv(sum.thermal_path, field, err)) {
                return false;
            }
            sum.thermal_done = true;
        }
    }
    return true;
}

void collect_netlist_counts(const Design& d, int& comps, int& nets) {
    comps = (int)d.nl.comps.size();
    nets = (int)d.nl.nets.size();
}

bool route_board(const Design& d, PcbBoard& board, RouteResult& res,
                 bool print_lines) {
    board = d.board;
    if (!vt_router_route(board, RouteOptions(), res)) {
        if (print_lines) {
            for (size_t i = 0; i < res.nets.size(); i++) {
                const RouteNetResult& nr = res.nets[i];
                if (!nr.ok) {
                    std::printf("  net %s FAILED: %s\n", nr.net.c_str(),
                                nr.message.c_str());
                }
            }
        }
        return false;
    }
    if (print_lines) {
        for (size_t i = 0; i < res.nets.size(); i++) {
            const RouteNetResult& nr = res.nets[i];
            std::printf(
                "  net %-12s ok  %2d connections, %2d segments, %2d vias, "
                "%7.2f mm\n",
                nr.net.c_str(), nr.connections, nr.segments, nr.vias,
                nr.length_m * 1000.0);
        }
    }
    return true;
}

void print_route_summary(const RouteResult& res) {
    std::printf("route: %d/%d nets routed, %d segments, %d vias, %.2f mm total\n",
                res.nets_routed, res.nets_total, res.segments, res.vias,
                res.length_m * 1000.0);
}

void print_si_report(const SiReport& rep, bool print_lines) {
    if (print_lines) {
        for (size_t i = 0; i < rep.violations.size(); i++) {
            const SiViolation& v = rep.violations[i];
            if (v.x_m != 0.0 || v.y_m != 0.0) {
                std::printf("  [%s] %s at (%.2f, %.2f) mm\n", v.rule.c_str(),
                            v.message.c_str(), v.x_m * 1000.0, v.y_m * 1000.0);
            } else {
                std::printf("  [%s] %s\n", v.rule.c_str(), v.message.c_str());
            }
        }
    }
    std::printf(
        "si: %d clearance, %d plane-split, %d crosstalk, %d z0 violation(s)\n",
        rep.clearance_count, rep.plane_split_count, rep.crosstalk_count,
        rep.z0_count);
}

int copy_matlab_scripts(const Design& d, std::vector<std::string>& copied,
                        std::string& err) {
    if (d.matlab_dir.empty()) {
        err = "MATLAB script folder not found (use --matlab <dir>)";
        return -1;
    }
    const char* names[] = {"analyze_veritrace.m", "verify_analytical.m"};
    std::error_code ec;
    std::filesystem::create_directories(d.out_dir + "/matlab", ec);
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        std::string src = d.matlab_dir + "/" + names[i];
        std::string dst = d.out_dir + "/matlab/" + names[i];
        std::string data;
        if (!read_file(src, data)) {
            err = "cannot read " + src;
            return -1;
        }
        if (!write_file(dst, data)) {
            err = "cannot write " + dst;
            return -1;
        }
        copied.push_back(dst);
    }
    return 0;
}

/* ---------------- commands ---------------- */

int cmd_check(const Design& d) {
    int comps = 0, nets = 0;
    collect_netlist_counts(d, comps, nets);
    std::printf("circuit %s: %d components, %d nets, %zu pins\n",
                d.project.c_str(), comps, nets, d.nl.pins.size());
    if (d.has_board) {
        std::printf(
            "board: %zu footprints, %.1f mm x %.1f mm, %zu planes, "
            "%zu keepouts, %zu verilog block(s), %zu test(s)\n",
            d.board.footprints.size(), d.board.w_m * 1000.0,
            d.board.h_m * 1000.0, d.board.planes.size(),
            d.board.keepouts.size(), d.parsed.circuit.verilogs.size(),
            d.parsed.circuit.tests.size());
    } else {
        std::printf("board: none, %zu verilog block(s), %zu test(s)\n",
                    d.parsed.circuit.verilogs.size(),
                    d.parsed.circuit.tests.size());
    }
    std::printf("check: ok\n");
    return 0;
}

int cmd_erc(const Design& d) {
    int errors = 0, warnings = 0;
    std::string err;
    if (!run_erc_analysis(d, true, errors, warnings, err)) {
        std::fprintf(stderr, "vtrace: erc: %s\n", err.c_str());
        return 1;
    }
    std::printf("erc: %d error(s), %d warning(s)\n", errors, warnings);
    return errors > 0 ? 1 : 0;
}

int cmd_sim(const Design& d) {
    SimSummary sum;
    std::string err;
    if (!simulate_design(d, sum, err)) {
        std::fprintf(stderr, "vtrace: sim: %s\n", err.c_str());
        return 1;
    }
    std::printf("op: %zu nets\n", sum.op_nets.size());
    for (size_t i = 0; i < sum.op_nets.size(); i++) {
        std::printf("  %-12s %9.4f V\n", sum.op_nets[i].c_str(),
                    sum.op_volts[i]);
    }
    if (sum.ac_done) {
        std::printf("ac: %d points -> %s\n", sum.ac_points,
                    sum.ac_path.c_str());
    }
    if (sum.tran_done) {
        std::printf("tran: %d steps -> %s\n", sum.tran_steps,
                    sum.tran_path.c_str());
    }
    if (sum.cosim_done) {
        std::printf("cosim: %s", sum.rtl_tool.c_str());
        for (size_t i = 0; i < sum.rtl_files.size(); i++) {
            std::printf(", rtl %s", sum.rtl_files[i].c_str());
        }
        std::printf(" -> %s, %s\n", sum.vcd_path.c_str(),
                    sum.mixed_path.c_str());
    }
    if (sum.thermal_done) {
        std::printf("thermal: max %.2f C at %s -> %s\n", sum.thermal_max_c,
                    sum.thermal_hot_ref.empty() ? "(none)"
                                                : sum.thermal_hot_ref.c_str(),
                    sum.thermal_path.c_str());
    }
    return 0;
}

int cmd_cosim(const Design& d) {
    if (d.parsed.circuit.verilogs.empty()) {
        std::fprintf(stderr, "vtrace: cosim: %s has no verilog block\n",
                     d.opt.vtc_path.c_str());
        return 1;
    }
    SimSummary sum;
    std::string err;
    if (!simulate_design(d, sum, err)) {
        std::fprintf(stderr, "vtrace: cosim: %s\n", err.c_str());
        return 1;
    }
    std::printf("rtl: %s, %zu block(s)%s\n", sum.rtl_tool.c_str(),
                d.parsed.circuit.verilogs.size(),
                sum.rtl_tool == "builtin evaluator"
                    ? " (deterministic evaluator)"
                    : "");
    for (size_t i = 0; i < d.parsed.circuit.verilogs.size(); i++) {
        const VerilogBlock& vb = d.parsed.circuit.verilogs[i];
        std::printf("  %s: %s, %.4g Hz", vb.name.c_str(), vb.file.c_str(),
                    vb.clock_hz);
        for (size_t p = 0; p < vb.params.size(); p++) {
            std::printf(", %s=%g", vb.params[p].name.c_str(),
                        vb.params[p].value);
        }
        std::printf("\n");
    }
    if (!sum.tran_done) {
        std::fprintf(stderr,
                     "vtrace: cosim: simulate block needs a tran analysis\n");
        return 1;
    }
    for (size_t i = 0; i < sum.tran_nets.size(); i++) {
        std::printf("  analog %-12s %7.3f V .. %7.3f V\n",
                    sum.tran_nets[i].c_str(), sum.tran_min[i],
                    sum.tran_max[i]);
    }
    std::printf("vcd: %s\n", sum.vcd_path.c_str());
    std::printf("mixed: %s\n", sum.mixed_path.c_str());
    std::printf("tran: %d steps -> %s\n", sum.tran_steps,
                sum.tran_path.c_str());
    return 0;
}

int cmd_test(const Design& d) {
    if (d.parsed.circuit.tests.empty()) {
        std::printf("test: no test blocks\n");
        return 0;
    }
    int passed = 0, failed = 0;
    std::string err;
    if (!evaluate_tests(d, true, passed, failed, err)) {
        std::fprintf(stderr, "vtrace: test: %s\n", err.c_str());
        return 1;
    }
    std::printf("test: %d passed, %d failed\n", passed, failed);
    return failed > 0 ? 1 : 0;
}

int cmd_route(const Design& d) {
    if (!d.has_board) {
        std::fprintf(stderr, "vtrace: route: %s has no board block\n",
                     d.opt.vtc_path.c_str());
        return 1;
    }
    PcbBoard board;
    RouteResult res;
    bool ok = route_board(d, board, res, true);
    print_route_summary(res);
    return ok ? 0 : 1;
}

int cmd_si(const Design& d) {
    if (!d.has_board) {
        std::fprintf(stderr, "vtrace: si: %s has no board block\n",
                     d.opt.vtc_path.c_str());
        return 1;
    }
    PcbBoard board;
    RouteResult res;
    if (!route_board(d, board, res, false)) {
        std::fprintf(stderr, "vtrace: si: routing did not converge\n");
        print_route_summary(res);
    }
    SiReport rep;
    vt_si_analyze(board, d.parsed, d.nl, vt_si_default_options(), rep);
    print_si_report(rep, true);
    return rep.clearance_count > 0 ? 1 : 0;
}

int cmd_gen_fw(const Design& d) {
    std::string err;
    FwGenOptions fo;
    fo.project = d.project;
    fo.out_dir = d.out_dir + "/firmware";
    FwGenResult fres;
    if (!vt_fw_generate(d.parsed, d.nl, fo, fres, err)) {
        std::fprintf(stderr, "vtrace: gen-fw: %s\n", err.c_str());
        return 1;
    }
    std::printf("firmware: %s\n", fres.pins_h_path.c_str());
    std::printf("firmware: %s\n", fres.post_h_path.c_str());
    std::printf("firmware: %s\n", fres.post_c_path.c_str());
    for (size_t i = 0; i < fres.diags.size(); i++) {
        std::printf("  note: %s\n", fres.diags[i].c_str());
    }
    BenchGenResult bres;
    if (!vt_bench_generate(d.parsed, d.nl, d.out_dir, bres, err)) {
        std::fprintf(stderr, "vtrace: gen-fw: %s\n", err.c_str());
        return 1;
    }
    std::printf("bench: %s\n", bres.plan_path.c_str());
    for (size_t i = 0; i < bres.diags.size(); i++) {
        std::printf("  note: %s\n", bres.diags[i].c_str());
    }
    return 0;
}

int cmd_gen_matlab(const Design& d) {
    std::vector<std::string> copied;
    std::string err;
    if (copy_matlab_scripts(d, copied, err) != 0) {
        std::fprintf(stderr, "vtrace: gen-matlab: %s\n", err.c_str());
        return 1;
    }
    for (size_t i = 0; i < copied.size(); i++) {
        std::printf("matlab: %s\n", copied[i].c_str());
    }
    return 0;
}

int cmd_build(const Design& d) {
    int hard_failures = 0;
    std::string err;
    int comps = 0, nets = 0;
    collect_netlist_counts(d, comps, nets);
    std::printf("[check] circuit %s: %d components, %d nets", d.project.c_str(),
                comps, nets);
    if (d.has_board) {
        std::printf(", board %.1f x %.1f mm, %zu footprints",
                    d.board.w_m * 1000.0, d.board.h_m * 1000.0,
                    d.board.footprints.size());
    }
    std::printf("\n");

    int erc_errors = 0, erc_warnings = 0;
    if (!run_erc_analysis(d, true, erc_errors, erc_warnings, err)) {
        std::fprintf(stderr, "vtrace: erc failed: %s\n", err.c_str());
        hard_failures++;
    } else {
        std::printf("[erc] %d error(s), %d warning(s)\n", erc_errors,
                    erc_warnings);
    }

    if (d.parsed.circuit.sim.op || d.parsed.circuit.sim.has_ac ||
        d.parsed.circuit.sim.has_tran || !d.parsed.circuit.verilogs.empty()) {
        SimSummary sum;
        if (!simulate_design(d, sum, err)) {
            std::fprintf(stderr, "vtrace: sim failed: %s\n", err.c_str());
            hard_failures++;
        } else {
            std::printf("[sim] op %zu nets", sum.op_nets.size());
            if (sum.ac_done) {
                std::printf(", ac %d points", sum.ac_points);
            }
            if (sum.tran_done) {
                std::printf(", tran %d steps", sum.tran_steps);
            }
            std::printf("\n");
            if (sum.cosim_done) {
                std::printf("[cosim] %s", sum.rtl_tool.c_str());
                for (size_t i = 0; i < sum.rtl_files.size(); i++) {
                    std::printf(", rtl %s", sum.rtl_files[i].c_str());
                }
                std::printf(" -> %s\n", sum.vcd_path.c_str());
            }
            if (sum.thermal_done) {
                std::printf("[thermal] max %.2f C at %s\n", sum.thermal_max_c,
                            sum.thermal_hot_ref.empty()
                                ? "(none)"
                                : sum.thermal_hot_ref.c_str());
            }
        }
    }

    if (!d.parsed.circuit.tests.empty()) {
        int passed = 0, failed = 0;
        if (!evaluate_tests(d, true, passed, failed, err)) {
            std::fprintf(stderr, "vtrace: test failed: %s\n", err.c_str());
            hard_failures++;
        } else {
            std::printf("[test] %d passed, %d failed\n", passed, failed);
            if (failed > 0) {
                hard_failures++;
            }
        }
    }

    PcbBoard routed = d.board;
    bool route_ok = true;
    if (d.has_board) {
        RouteResult res;
        route_ok = route_board(d, routed, res, false);
        print_route_summary(res);
        if (!route_ok) {
            hard_failures++;
        }
        SiReport rep;
        vt_si_analyze(routed, d.parsed, d.nl, vt_si_default_options(), rep);
        print_si_report(rep, true);
    }

    if (d.has_board) {
        ExportOptions eo;
        eo.project = d.project;
        eo.out_dir = d.opt.out_root;
        eo.matlab_dir = d.matlab_dir;
        ExportResult eres;
        if (!vt_export_all(routed, d.parsed, d.nl, d.db, eo, eres, err)) {
            std::fprintf(stderr, "vtrace: export failed: %s\n", err.c_str());
            hard_failures++;
        } else {
            std::printf("[export] %zu files under %s (pcb/, matlab/)\n",
                        eres.files.size(), d.out_dir.c_str());
        }
    } else {
        std::vector<std::string> copied;
        if (copy_matlab_scripts(d, copied, err) != 0) {
            std::fprintf(stderr, "vtrace: gen-matlab failed: %s\n",
                         err.c_str());
            hard_failures++;
        } else {
            std::printf("[matlab] %zu script(s) under %s/matlab\n",
                        copied.size(), d.out_dir.c_str());
        }
    }

    if (!d.parsed.circuit.tests.empty()) {
        FwGenOptions fo;
        fo.project = d.project;
        fo.out_dir = d.out_dir + "/firmware";
        FwGenResult fres;
        if (!vt_fw_generate(d.parsed, d.nl, fo, fres, err)) {
            std::fprintf(stderr, "vtrace: gen-fw failed: %s\n", err.c_str());
            hard_failures++;
        } else {
            std::printf("[firmware] %s, %s, %s\n", fres.pins_h_path.c_str(),
                        fres.post_h_path.c_str(), fres.post_c_path.c_str());
        }
        BenchGenResult bres;
        if (!vt_bench_generate(d.parsed, d.nl, d.out_dir, bres, err)) {
            std::fprintf(stderr, "vtrace: bench plan failed: %s\n",
                         err.c_str());
            hard_failures++;
        } else {
            std::printf("[bench] %s\n", bres.plan_path.c_str());
        }
    }

    std::printf("build: %s\n", hard_failures == 0 ? "ok" : "FAILED");
    return hard_failures == 0 ? 0 : 1;
}

}  /* namespace */

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fputs(kUsage, stderr);
        return 2;
    }
    std::string command = argv[1];
    if (command == "-h" || command == "--help" || command == "help") {
        std::fputs(kUsage, stdout);
        return 0;
    }
    CliOptions opt;
    opt.command = command;
    std::vector<std::string> positional;
    for (int i = 2; i < argc; i++) {
        std::string arg = argv[i];
        if (arg == "--out" || arg == "--project" || arg == "--matlab") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "vtrace: %s needs a value\n", arg.c_str());
                return 2;
            }
            std::string val = argv[++i];
            if (arg == "--out") {
                opt.out_root = val;
            } else if (arg == "--project") {
                opt.project = val;
            } else {
                opt.matlab_dir = val;
            }
        } else if (!arg.empty() && arg[0] == '-') {
            std::fprintf(stderr, "vtrace: unknown option %s\n", arg.c_str());
            return 2;
        } else {
            positional.push_back(arg);
        }
    }
    if (positional.empty()) {
        std::fprintf(stderr, "vtrace: missing design file\n%s", kUsage);
        return 2;
    }
    opt.vtc_path = positional[0];

    static const char* kCommands[] = {
        "check", "erc", "sim", "cosim", "test",
        "route", "si", "gen-fw", "gen-matlab", "build"};
    bool known = false;
    for (size_t i = 0; i < sizeof(kCommands) / sizeof(kCommands[0]); i++) {
        if (command == kCommands[i]) {
            known = true;
        }
    }
    if (!known) {
        std::fprintf(stderr, "vtrace: unknown command '%s'\n%s", command.c_str(),
                     kUsage);
        return 2;
    }

    Design design;
    if (!prepare_design(opt, design)) {
        return 1;
    }
    std::printf("vtrace %s %s\n", command.c_str(), opt.vtc_path.c_str());
    if (command == "check") {
        return cmd_check(design);
    }
    if (command == "erc") {
        return cmd_erc(design);
    }
    if (command == "sim") {
        return cmd_sim(design);
    }
    if (command == "cosim") {
        return cmd_cosim(design);
    }
    if (command == "test") {
        return cmd_test(design);
    }
    if (command == "route") {
        return cmd_route(design);
    }
    if (command == "si") {
        return cmd_si(design);
    }
    if (command == "gen-fw") {
        return cmd_gen_fw(design);
    }
    if (command == "gen-matlab") {
        return cmd_gen_matlab(design);
    }
    return cmd_build(design);
}
