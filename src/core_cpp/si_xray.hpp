#ifndef VTRACE_CORE_SI_XRAY_HPP
#define VTRACE_CORE_SI_XRAY_HPP

#include "netlist.hpp"
#include "parser.hpp"
#include "pcb_model.hpp"

#include <string>
#include <vector>

namespace vtrace {

enum class SiViolationKind { Clearance, PlaneSplit, Crosstalk, Impedance };

struct SiViolation {
    SiViolationKind kind;
    std::string rule;       /* clearance, plane_split, crosstalk, z0 */
    std::string net;        /* offending (or constrained) net */
    std::string other_net;  /* second net, or the cut plane net */
    std::string layer;      /* layer text, e.g. "F.Cu" */
    std::string detail;     /* keepout slot name for plane splits */
    double x_m;
    double y_m;
    double measured;
    double limit;
    std::string message;
};

struct SiNetSummary {
    std::string net;
    bool has_z0;
    double z0_ohm;
    double z0_target_ohm;
    double worst_crosstalk_db;  /* -200 when no parallel coupling found */
    int split_crossings;

    SiNetSummary()
        : has_z0(false), z0_ohm(0.0), z0_target_ohm(0.0),
          worst_crosstalk_db(-200.0), split_crossings(0) {}
};

struct SiOptions {
    double rise_time_s;        /* edge rate of the crosstalk estimate */
    double z0_tol_fraction;    /* relative Z0 acceptance window */
    double coupling_range_m;   /* max gap scanned; 0 selects 2 * dielectric */
    double clearance_m;        /* 0 selects board.route_clearance_m */
    double track_width_m;      /* 0 selects board.route_width_m */

    SiOptions()
        : rise_time_s(1e-9), z0_tol_fraction(0.10), coupling_range_m(0.0),
          clearance_m(0.0), track_width_m(0.0) {}
};

struct SiReport {
    std::vector<SiViolation> violations;
    std::vector<SiNetSummary> nets;
    int clearance_count;
    int plane_split_count;
    int crosstalk_count;
    int z0_count;

    SiReport()
        : clearance_count(0), plane_split_count(0), crosstalk_count(0),
          z0_count(0) {}
};

/* Constraint attributes honoured:
     net X { z0_target: 50ohm }         microstrip impedance check
     net X { max_crosstalk_db: -30 }    parallel-run crosstalk limit
     net X { high_speed: true }         applies a -30 dB limit when no
                                        explicit max_crosstalk_db is set */
SiOptions vt_si_default_options();

/* Geometric DRC, B.Cu plane-split return-path detection (exact 2D
   segment/rectangle clipping), parallel-run crosstalk scan and microstrip
   Z0 validation. */
void vt_si_analyze(const PcbBoard& board, const ParseResult& parsed,
                   const Netlist& nl, const SiOptions& opts, SiReport& out);

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_SI_XRAY_HPP */
