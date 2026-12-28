#ifndef VTRACE_CORE_NETLIST_HPP
#define VTRACE_CORE_NETLIST_HPP

#include "parser.hpp"
#include "parts_db.hpp"

#include <map>
#include <string>
#include <vector>

namespace vtrace {

struct NetlistPin {
    std::string ref;
    std::string pin;
    std::string net;
    int line;
};

struct NetlistComp {
    std::string ref;
    std::string part_name;     /* empty for passives */
    std::string category;      /* resistor, capacitor, inductor, or part category */
    bool is_passive;
    double value;              /* scaled passive value */
    double max_power_w;        /* W; 0 means not checked */
    std::map<std::string, std::string> str_attrs;
    std::map<std::string, double> num_attrs;
    std::string net_a;         /* series element terminal 1 */
    std::string net_b;         /* series element terminal 2 */
    int decl_line;
    int decl_col;
};

struct NetlistShort {
    std::string net_a;
    std::string net_b;
    int line;
};

struct Netlist {
    int circuit_line;
    std::vector<std::string> nets;
    std::vector<NetlistPin> pins;
    std::vector<NetlistComp> comps;
    std::map<std::string, double> rails;   /* rail name -> volts */
    std::vector<NetlistShort> shorts;
    bool has_gnd;
    std::string gnd_net;
    std::vector<std::string> diags;        /* build diagnostics */
};

/* Resolves connection chains into nets. Bare identifiers resolve in order:
   declared power rail, ground, declared component reference (series element),
   or a new net name. A series two-terminal component maps terminal 1 to the
   previous net and terminal 2 to the next net; a (A, B) group places both
   components in parallel between the same two nets. Module instantiations
   are expanded with parameter overrides and their port pins are unioned
   with the module-internal nets they reference. */
bool vt_build_netlist(const ParseResult& parsed, const PartsDb& db, Netlist& out);

const NetlistComp* vt_netlist_find_comp(const Netlist& nl, const std::string& ref);
std::vector<const NetlistPin*> vt_netlist_pins_on(const Netlist& nl,
                                                  const std::string& net);

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_NETLIST_HPP */