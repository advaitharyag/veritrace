#ifndef VTRACE_CORE_COSIM_HPP
#define VTRACE_CORE_COSIM_HPP

#include "mna.h"
#include "netlist.hpp"

#include <map>
#include <string>
#include <vector>

namespace vtrace {

/* Digital waveform of one RTL output, sampled once per clock cycle.
   levels[i] is the value observed during times[i] .. times[i+1]. */
struct CosimSignal {
    std::string name;
    std::vector<int> levels;

    CosimSignal() {}
    explicit CosimSignal(std::string n) : name(std::move(n)) {}
};

struct CosimResult {
    std::vector<double> times;          /* seconds, ascending */
    std::vector<CosimSignal> signals;   /* digital outputs of the design */
    bool from_iverilog;                 /* true when iverilog+vvp ran */

    CosimResult() : from_iverilog(false) {}
};

/* Drives one input port high during [t_start, t_end). */
struct CosimStimulus {
    std::string input;
    double t_start;
    double t_end;
    int level;

    CosimStimulus() : t_start(0.0), t_end(0.0), level(0) {}
    CosimStimulus(std::string n, double a, double b, int v)
        : input(std::move(n)), t_start(a), t_end(b), level(v) {}
};

struct CosimOptions {
    double t_stop;                            /* simulate up to this time */
    std::map<std::string, int> input_defaults; /* input values at t = 0 */
    std::vector<CosimStimulus> stimulus;
};

/* Module shape extracted from a design file, used to build the iverilog
   testbench and to validate parameters. */
struct VlogModuleInfo {
    std::string name;
    std::vector<std::string> param_names;
    std::vector<double> param_defaults;
    struct Port {
        std::string name;
        bool is_input;
        bool is_output;
        int width;
        bool is_reg;
        Port() : is_input(false), is_output(false), width(1), is_reg(false) {}
    };
    std::vector<Port> ports;
};

/* Locates a tool (e.g. "iverilog") on PATH. Appends .exe on Windows. */
bool vt_cosim_find_tool(const std::string& base, std::string& path,
                        std::string& err);

/* Parses one Verilog design file with the built-in subset parser and
   reports its module name, parameters and ports. The subset covers the
   constructs used by the synthesizable modules in hdl/: parameters,
   ports, wire/reg declarations with ranges, continuous assign, and
   always @(posedge clk) blocks with if/else and blocking/nonblocking
   assignments. */
bool vt_cosim_parse_module(const std::string& verilog_path,
                           VlogModuleInfo& out, std::string& err);

/* Runs the design with the built-in deterministic evaluator. Registers
   start at zero; inputs come from opts.input_defaults and opts.stimulus.
   Samples are taken at t = 0, T, 2T, ... up to t_stop, where T is the
   clock period; sample k reflects the state after the posedge at k*T
   (sample 0 is the pre-edge initial state). */
bool vt_cosim_run_builtin(const std::string& verilog_path,
                          const std::map<std::string, double>& params,
                          double clock_hz, double t_stop,
                          const CosimOptions& opts,
                          CosimResult& out, std::string& err);

/* Runs the design through iverilog + vvp using a generated self-checking
   testbench, then resamples the dumped VCD onto the same clock grid the
   builtin evaluator uses. */
bool vt_cosim_run_iverilog(const std::string& verilog_path,
                           const VlogModuleInfo& info,
                           const std::map<std::string, double>& params,
                           double clock_hz, double t_stop,
                           const CosimOptions& opts,
                           CosimResult& out, std::string& err);

/* Prefers iverilog+vvp when both are on PATH, otherwise uses the builtin
   evaluator. Sets out.from_iverilog accordingly. */
bool vt_cosim_run(const std::string& verilog_path,
                  const VlogModuleInfo& info,
                  const std::map<std::string, double>& params,
                  double clock_hz, double t_stop,
                  const CosimOptions& opts,
                  CosimResult& out, std::string& err);

/* Writes the digital waveforms as an IEEE 1364 VCD (timescale 1 ns). */
bool vt_cosim_write_vcd(const CosimResult& res, const std::string& path,
                        std::string& err);

/* Reads a VCD written by iverilog and resamples the named signals onto
   the clock grid t = 0, T, 2T, ... up to t_stop. */
bool vt_cosim_read_vcd(const std::string& path, double clock_hz,
                       double t_stop,
                       const std::vector<std::string>& signal_names,
                       CosimResult& out, std::string& err);

/* One RTL output coupled into the analog circuit as a time-varying
   Thevenin source: a voltage source of vhigh/vlow with series rout. */
struct TheveninSource {
    int vsrc_idx;         /* MNA element index of the driving source */
    int signal_index;     /* index into CosimResult.signals */
    double vhigh;
    double vlow;
};

struct CosimAnalog {
    vt_mna *s;                            /* owned; caller calls vt_mna_free */
    std::map<std::string, int> net_node;  /* net name -> MNA node index */
    std::map<std::string, int> comp_elem; /* component ref -> element index */
    std::map<std::string, int> rail_elem; /* power rail -> VSRC element index */
    std::vector<TheveninSource> thev;

    CosimAnalog() : s(NULL) {}
};

struct CosimDriver {
    CosimAnalog *ana;
    const CosimResult *res;
};

/* Builds the analog circuit from the netlist: passives R/C/L between
   their nets, an ideal voltage source per power rail, and one Thevenin
   source per verilog out target (VSRC from the target net to an internal
   node, then rout from that node to ground). Library parts are mapped to
   their device models: category "led" to the exponential LED with its
   emission current derived from the vf and max_i attributes (2.0 V at
   20 mA when absent, 5 ohm series resistance), category "diode" to the
   1N4148 diode, category "mosfet" to the level-1 2N7002 NMOS switch and
   AMS1117-x.y to the behavioral LDO whose setpoint comes from the part
   name. Remaining IC pins are treated as high-impedance. comp_elem and
   rail_elem record the element index of every stamped component and rail
   source. Returns false with err set on allocation, missing-pin or
   missing-target failures. */
bool vt_cosim_build_analog(const Netlist& nl,
                           const std::vector<VerilogBlock>& blocks,
                           const CosimResult& res,
                           CosimAnalog& out, std::string& err);

/* Step-hook entry point for vt_mna_set_step_hook: user_data points to a
   CosimDriver; updates every Thevenin source from the sampled waveform
   at time t before the step is stamped. */
void vt_cosim_step_hook(void *user_data, int step, double t);

/* Samples signal idx of res at time t (piecewise constant between
   grid points). Returns 0 when the waveform is empty. */
int vt_cosim_sample_level(const CosimResult& res, int signal_index,
                          double t);

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_COSIM_HPP */