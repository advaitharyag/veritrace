#ifndef VTRACE_CORE_ROUTER_HPP
#define VTRACE_CORE_ROUTER_HPP

#include "pcb_model.hpp"

#include <string>
#include <vector>

namespace vtrace {

struct RouteOptions {
    double grid_m;          /* grid pitch; 0 or less selects 0.25 mm */
    double width_m;         /* track width; 0 selects board.route_width_m */
    double clearance_m;     /* gap; 0 selects board.route_clearance_m */
    double via_cost;        /* layer change cost in grid steps */
    double via_d_m;         /* via copper diameter */
    double via_drill_m;     /* via drill diameter */
    int max_expansions;     /* per connection search cap */

    RouteOptions()
        : grid_m(0.25e-3), width_m(0.0), clearance_m(0.0), via_cost(16.0),
          via_d_m(0.6e-3), via_drill_m(0.3e-3), max_expansions(300000) {}
};

struct RouteNetResult {
    std::string net;
    bool ok;
    int connections;        /* pad-to-tree connections made */
    int segments;           /* tracks emitted */
    int vias;               /* vias emitted */
    double length_m;        /* total track length */
    std::string message;

    RouteNetResult()
        : ok(false), connections(0), segments(0), vias(0), length_m(0.0) {}
};

struct RouteResult {
    bool ok;
    int nets_total;
    int nets_routed;
    int nets_failed;
    int segments;
    int vias;
    double length_m;
    std::vector<RouteNetResult> nets;

    RouteResult()
        : ok(false), nets_total(0), nets_routed(0), nets_failed(0),
          segments(0), vias(0), length_m(0.0) {}
};

/* Routes every multi-pad net on F.Cu and B.Cu on a clearance-inflated grid
   with A*. Non-manual tracks and vias are dropped first; manual copper is
   preserved and serves as routing targets and obstacles. Nets that own a
   copper plane connect their pads to it with via-in-pad. Returns true when
   every routable net converged. */
bool vt_router_route(PcbBoard& board, const RouteOptions& opts,
                     RouteResult& out);

/* Incremental reroute after moving one footprint: replaces only the
   non-manual copper of the nets touching that footprint. */
bool vt_router_reroute(PcbBoard& board, const std::string& moved_ref,
                       const RouteOptions& opts, RouteResult& out);

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_ROUTER_HPP */
