#ifndef VTRACE_CORE_ERC_HPP
#define VTRACE_CORE_ERC_HPP

#include "netlist.hpp"
#include "parts_db.hpp"

#include <map>
#include <string>
#include <vector>

namespace vtrace {

enum class ErcSeverity { Error, Warning };

struct ErcDiagnostic {
    ErcSeverity severity;
    std::string rule;          /* overvoltage, logic_mismatch, ... */
    std::string message;
    int line;                  /* .vtc line number, 0 for circuit-wide */
    std::string ref;
    std::string pin;
    std::string datasheet_ref;
};

/* Simulation results feeding the power and current rules. Rail voltages are
   seeded automatically from the netlist; this map covers the remaining nets
   (e.g. analog nodes solved by the C11 MNA engine). */
struct ErcContext {
    std::map<std::string, double> net_voltage;       /* net -> volts */
    std::map<std::string, double> component_power_w; /* ref -> watts */
    std::map<std::string, double> pin_current_ma;    /* "REF.PIN" -> mA */
};

/* Datasheet-grounded formal ERC. Every diagnostic carries the exact .vtc
   line and the datasheet citation that justifies the rule. */
void vt_run_erc(const Netlist& nl, const PartsDb& db, const ErcContext& ctx,
                std::vector<ErcDiagnostic>& out);

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_ERC_HPP */