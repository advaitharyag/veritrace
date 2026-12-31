#include "export.hpp"
#include "netlist.hpp"
#include "parser.hpp"
#include "parts_db.hpp"
#include "pcb_model.hpp"
#include "router.hpp"
#include "si_math.h"
#include "si_xray.hpp"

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

/* Balanced S-expression check with quoted-string handling. */
static bool sexpr_balanced(const std::string& text) {
    int depth = 0;
    bool in_str = false;
    for (size_t i = 0; i < text.size(); i++) {
        char c = text[i];
        if (in_str) {
            if (c == '\\' && i + 1 < text.size()) {
                i++;
            } else if (c == '"') {
                in_str = false;
            }
            continue;
        }
        if (c == '"') {
            in_str = true;
        } else if (c == '(') {
            depth++;
        } else if (c == ')') {
            depth--;
            if (depth < 0) {
                return false;
            }
        }
    }
    return depth == 0 && !in_str;
}

static size_t count_substr(const std::string& text, const std::string& needle) {
    size_t n = 0;
    size_t pos = 0;
    while ((pos = text.find(needle, pos)) != std::string::npos) {
        n++;
        pos += needle.size();
    }
    return n;
}

/* Small disjoint-set helper for the router connectivity check. */
struct Dsu {
    std::vector<int> parent;
    explicit Dsu(size_t n) : parent(n) {
        for (size_t i = 0; i < n; i++) {
            parent[i] = (int)i;
        }
    }
    int find(int a) {
        while (parent[a] != a) {
            parent[a] = parent[parent[a]];
            a = parent[a];
        }
        return a;
    }
    void unite(int a, int b) {
        a = find(a);
        b = find(b);
        if (a != b) {
            parent[a] = b;
        }
    }
};

static bool same_point(PcbPoint a, PcbPoint b) {
    return std::fabs(a.x - b.x) <= 1e-9 && std::fabs(a.y - b.y) <= 1e-9;
}

/* Every placed pad of net must be joined to every other pad by the net's
   tracks and vias. Tracks join at shared endpoints on the same layer, and
   at vias, which join F.Cu and B.Cu. */
static bool net_connected(const PcbBoard& board, const std::string& net) {
    struct Seg {
        PcbPoint a;
        PcbPoint b;
        PcbLayer layer;
    };
    std::vector<PcbPoint> pads;
    for (const PcbFootprint& fp : board.footprints) {
        if (!fp.has_place) {
            continue;
        }
        for (const PcbPad& pad : fp.pads) {
            if (pad.net == net) {
                pads.push_back(vt_pcb_pad_world(fp, pad));
            }
        }
    }
    if (pads.size() < 2) {
        return true;
    }
    std::vector<Seg> segs;
    for (const PcbTrack& tr : board.tracks) {
        if (tr.net != net) {
            continue;
        }
        for (size_t i = 0; i + 1 < tr.points.size(); i++) {
            segs.push_back(Seg{tr.points[i], tr.points[i + 1], tr.layer});
        }
    }
    std::vector<PcbPoint> vias;
    for (const PcbVia& v : board.vias) {
        if (v.net == net) {
            vias.push_back(PcbPoint(v.x_m, v.y_m));
        }
    }
    /* a net that owns a copper plane is connected when every pad has a via
       tying it to the plane */
    bool has_plane = false;
    for (const PcbPlane& pl : board.planes) {
        if (pl.net == net) {
            has_plane = true;
        }
    }
    if (has_plane) {
        for (size_t p = 0; p < pads.size(); p++) {
            bool tied = false;
            for (size_t v = 0; v < vias.size(); v++) {
                if (same_point(vias[v], pads[p])) {
                    tied = true;
                    break;
                }
            }
            if (!tied) {
                return false;
            }
        }
        return true;
    }
    size_t np = pads.size();
    size_t ns = segs.size();
    size_t nv = vias.size();
    Dsu dsu(np + ns + nv);
    for (size_t s = 0; s < ns; s++) {
        for (size_t p = 0; p < np; p++) {
            if (same_point(segs[s].a, pads[p]) || same_point(segs[s].b, pads[p])) {
                dsu.unite((int)(np + s), (int)p);
            }
        }
        for (size_t v = 0; v < nv; v++) {
            if (same_point(segs[s].a, vias[v]) || same_point(segs[s].b, vias[v])) {
                dsu.unite((int)(np + s), (int)(np + ns + v));
            }
        }
        for (size_t t = s + 1; t < ns; t++) {
            if (segs[s].layer != segs[t].layer) {
                continue;
            }
            if (same_point(segs[s].a, segs[t].a) || same_point(segs[s].a, segs[t].b) ||
                same_point(segs[s].b, segs[t].a) || same_point(segs[s].b, segs[t].b)) {
                dsu.unite((int)(np + s), (int)(np + t));
            }
        }
    }
    int root = dsu.find(0);
    for (size_t p = 1; p < np; p++) {
        if (dsu.find((int)p) != root) {
            return false;
        }
    }
    return true;
}

static PcbTrack make_track(const std::string& net, PcbLayer layer, double width_m,
                           double x0, double y0, double x1, double y1) {
    PcbTrack t;
    t.net = net;
    t.layer = layer;
    t.width_m = width_m;
    t.points.push_back(PcbPoint(x0, y0));
    t.points.push_back(PcbPoint(x1, y1));
    t.manual = true;
    return t;
}

/* ---------------- fixture: small two-layer routing board ---------------- */

static const char* kRouteVtc =
    "circuit \"route_test\" {\n"
    "    power VCC_5V = 5.0V\n"
    "    U1 = part(\"AMS1117-3.3\")\n"
    "    R1 = 10k\n"
    "    R2 = 20k\n"
    "    C1 = 100nF\n"
    "    VCC_5V -- U1.VIN\n"
    "    U1.VOUT -- out3v3\n"
    "    out3v3 -- R1 -- mid -- R2 -- GND\n"
    "    mid -- C1 -- GND\n"
    "    U1.GND -- GND\n"
    "    board {\n"
    "        size 30mm, 20mm\n"
    "        stackup \"2L_FR4_1.6mm\" { er: 4.5, copper: 35um, dielectric: 1.53mm }\n"
    "        place U1 at 6mm, 10mm rot 0\n"
    "        place R1 at 14mm, 6mm rot 0\n"
    "        place R2 at 14mm, 14mm rot 0\n"
    "        place C1 at 21mm, 10mm rot 90\n"
    "        route all width 0.25mm clearance 0.20mm\n"
    "    }\n"
    "}\n";

/* ---------------- fixture: CAN sensor node board ---------------- */

static const char* kCanNodeVtc =
    "circuit \"can_sensor_node\" {\n"
    "    power VCC_5V = 5.0V\n"
    "    power VCC_3V3 = 3.3V\n"
    "\n"
    "    U1 = part(\"AMS1117-3.3\")\n"
    "    U2 = part(\"MCU_CORTEX_M4\")\n"
    "    U3 = part(\"TJA1051T\")\n"
    "    R1 = 10k { pkg: \"0603\", tol: 1%, max_power: 0.1W }\n"
    "    R2 = 20k { pkg: \"0603\", tol: 1%, max_power: 0.1W }\n"
    "    C1 = 100nF { pkg: \"0603\", rating: 25V }\n"
    "    C_IN = 10uF { pkg: \"0805\", rating: 16V }\n"
    "    C_OUT = 22uF { pkg: \"0805\", rating: 16V }\n"
    "    D1 = part(\"LED_RED\") { vf: 2.0V, max_i: 20mA }\n"
    "    R_LED = 220\n"
    "\n"
    "    VCC_5V -- U1.VIN\n"
    "    VCC_5V -- C_IN -- GND\n"
    "    U1.VOUT -- VCC_3V3 -- C_OUT -- GND\n"
    "    U1.GND -- GND\n"
    "    VCC_3V3 -- U2.VDD\n"
    "    GND -- U2.VSS\n"
    "\n"
    "    VCC_5V -- R1 -- adc_sense -- (R2, C1) -- GND\n"
    "    adc_sense -- U2.ADC0\n"
    "\n"
    "    verilog pwm_drv \"hdl/pwm_controller.v\" {\n"
    "        param DUTY = 50\n"
    "        clock 100kHz\n"
    "        out pwm_out -> U2.PWM0 { vhigh: 3.3V, vlow: 0.0V, rout: 50ohm }\n"
    "    }\n"
    "    U2.PWM0 -- R_LED -- D1.A\n"
    "    D1.K -- GND\n"
    "\n"
    "    constraints {\n"
    "        net adc_sense { max_voltage: 3.3V, z0_target: 50ohm }\n"
    "        net U2.PWM0 { high_speed: true, max_crosstalk_db: -30 }\n"
    "        require decoupling on U2.VDD within 5mm\n"
    "    }\n"
    "\n"
    "    test \"adc_dc_bias\" {\n"
    "        voltage adc_sense = 3.33V +- 2%\n"
    "    }\n"
    "    test \"rail_3v3\" {\n"
    "        voltage VCC_3V3 = 3.3V +- 3%\n"
    "    }\n"
    "\n"
    "    board {\n"
    "        size 60mm, 40mm\n"
    "        stackup \"2L_FR4_1.6mm\" { er: 4.5, copper: 35um, dielectric: 1.53mm }\n"
    "        plane GND on B.Cu\n"
    "        keepout gnd_slot on B.Cu rect(28mm, 5mm, 4mm, 28mm)\n"
    "        place U1 at 12mm, 12mm rot 0\n"
    "        place U2 at 42mm, 20mm rot 0\n"
    "        place U3 at 46mm, 32mm rot 0\n"
    "        place R1 at 22mm, 14mm rot 0\n"
    "        place R2 at 22mm, 20mm rot 90\n"
    "        place C1 at 22mm, 26mm rot 0\n"
    "        place C_IN at 6mm, 12mm rot 90\n"
    "        place C_OUT at 17mm, 12mm rot 90\n"
    "        place R_LED at 32mm, 10mm rot 0\n"
    "        place D1 at 36mm, 10mm rot 0\n"
    "        testpoints auto from tests\n"
    "        route all width 0.25mm clearance 0.20mm\n"
    "    }\n"
    "}\n";

static bool load_board(const std::string& vtc, const PartsDb& db,
                       ParseResult& parsed, Netlist& nl, PcbBoard& board) {
    if (!vt_parse(vtc, parsed)) {
        std::printf("parse failed: %s\n",
                    parsed.diagnostics.empty()
                        ? "(no diagnostics)"
                        : parsed.diagnostics[0].message.c_str());
        return false;
    }
    if (!vt_build_netlist(parsed, db, nl)) {
        std::printf("netlist build failed\n");
        return false;
    }
    std::string err;
    if (!vt_build_pcb(parsed, nl, db, board, err)) {
        std::printf("pcb build failed: %s\n", err.c_str());
        return false;
    }
    return true;
}

int main() {
    PartsDb db;

    /* ---- 1. PCB model: footprints, pads, placement, rotation ---- */
    {
        ParseResult parsed;
        CHECK(vt_parse(kCanNodeVtc, parsed));
        Netlist nl;
        CHECK(vt_build_netlist(parsed, db, nl));
        PcbBoard board;
        std::string err;
        CHECK(vt_build_pcb(parsed, nl, db, board, err));
        CHECK(err.empty());
        CHECK_NEAR(board.w_m, 60e-3, 1e-12);
        CHECK_NEAR(board.h_m, 40e-3, 1e-12);
        CHECK(board.stackup.copper_layers == 2);
        CHECK_NEAR(board.stackup.er, 4.5, 1e-12);
        CHECK_NEAR(board.stackup.dielectric_m, 1.53e-3, 1e-12);
        CHECK_NEAR(board.stackup.thickness_m, 1.6e-3, 1e-12);
        CHECK_NEAR(board.route_width_m, 0.25e-3, 1e-12);
        CHECK_NEAR(board.route_clearance_m, 0.2e-3, 1e-12);
        CHECK(board.planes.size() == 1);
        CHECK(board.planes[0].net == "GND");
        CHECK(board.planes[0].layer == PcbLayer::B_Cu);
        CHECK(board.keepouts.size() == 1);
        CHECK(board.keepouts[0].name == "gnd_slot");
        CHECK(board.keepouts[0].layer == PcbLayer::B_Cu);
        CHECK_NEAR(board.keepouts[0].rect.x, 28e-3, 1e-12);
        CHECK_NEAR(board.keepouts[0].rect.w, 4e-3, 1e-12);
        CHECK(board.footprints.size() == 10);

        const PcbFootprint* u1 = vt_pcb_find_footprint(board, "U1");
        CHECK(u1 != nullptr);
        if (u1 != nullptr) {
            CHECK(u1->has_place);
            CHECK(u1->package == "SOT-223");
            CHECK(u1->pads.size() == 3);
            CHECK_NEAR(u1->x_m, 12e-3, 1e-12);
        }
        const PcbFootprint* r2 = vt_pcb_find_footprint(board, "R2");
        CHECK(r2 != nullptr);
        if (r2 != nullptr) {
            CHECK(r2->package == "0603");
            CHECK(r2->pads.size() == 2);
            /* rot 90: the two pads line up along y */
            PcbPoint p1 = vt_pcb_pad_world(*r2, r2->pads[0]);
            PcbPoint p2 = vt_pcb_pad_world(*r2, r2->pads[1]);
            CHECK_NEAR(p1.x, 22e-3, 1e-12);
            CHECK_NEAR(p2.x, 22e-3, 1e-12);
            CHECK_NEAR(std::fabs(p1.y - p2.y), 1.5e-3, 1e-9);
            CHECK_NEAR(0.5 * (p1.y + p2.y), 20e-3, 1e-12);
            /* pad nets from the netlist */
            CHECK(r2->pads[0].net == "adc_sense");
            CHECK(r2->pads[1].net == "GND");
        }
        const PcbFootprint* d1 = vt_pcb_find_footprint(board, "D1");
        CHECK(d1 != nullptr);
        if (d1 != nullptr) {
            CHECK(d1->pads.size() == 2);
            CHECK(d1->pads[0].net == "D1.A");
            CHECK(d1->pads[1].net == "GND");
        }
        /* geometry helpers */
        PcbRect slot(28e-3, 5e-3, 4e-3, 28e-3);
        CHECK(vt_geom_seg_rect_intersect(PcbPoint(20e-3, 20e-3),
                                         PcbPoint(40e-3, 20e-3), slot));
        CHECK(!vt_geom_seg_rect_intersect(PcbPoint(20e-3, 2e-3),
                                          PcbPoint(40e-3, 2e-3), slot));
        CHECK_NEAR(vt_geom_point_seg_dist(PcbPoint(0, 5e-3), PcbPoint(0, 0),
                                          PcbPoint(10e-3, 0)),
                   5e-3, 1e-12);
        PcbPoint isect;
        CHECK(vt_geom_segs_intersect(PcbPoint(0, 0), PcbPoint(10e-3, 10e-3),
                                     PcbPoint(0, 10e-3), PcbPoint(10e-3, 0),
                                     &isect));
        CHECK_NEAR(isect.x, 5e-3, 1e-12);
        CHECK_NEAR(isect.y, 5e-3, 1e-12);
        CHECK(!vt_geom_segs_intersect(PcbPoint(0, 0), PcbPoint(10e-3, 0),
                                      PcbPoint(0, 5e-3), PcbPoint(10e-3, 5e-3),
                                      nullptr));
    }

    /* ---- 2. Router convergence on a plane-free two-layer board ---- */
    PcbBoard routed_small;
    {
        PartsDb db2;
        ParseResult parsed;
        Netlist nl;
        PcbBoard board;
        CHECK(load_board(kRouteVtc, db2, parsed, nl, board));
        RouteOptions opts;
        RouteResult res;
        CHECK(vt_router_route(board, opts, res));
        CHECK(res.ok);
        CHECK(res.nets_total == 3);
        CHECK(res.nets_routed == 3);
        CHECK(res.nets_failed == 0);
        CHECK(res.segments > 0);
        CHECK(res.length_m > 0.0);
        for (const RouteNetResult& nr : res.nets) {
            CHECK(nr.ok);
            CHECK(nr.segments > 0);
            CHECK(net_connected(board, nr.net));
        }
        /* the router obeys clearance: the SI DRC reports nothing */
        SiReport si;
        vt_si_analyze(board, parsed, nl, vt_si_default_options(), si);
        CHECK(si.clearance_count == 0);
        CHECK(si.plane_split_count == 0);
        routed_small = board;

        /* manual copper is preserved and acts as a routing target */
        PcbBoard manual_board;
        CHECK(load_board(kRouteVtc, db2, parsed, nl, manual_board));
        manual_board.tracks.push_back(
            make_track("out3v3", PcbLayer::F_Cu, 0.25e-3, 6e-3, 8e-3, 10e-3,
                       7e-3));
        RouteResult res2;
        CHECK(vt_router_route(manual_board, opts, res2));
        CHECK(res2.ok);
        bool manual_found = false;
        for (const PcbTrack& tr : manual_board.tracks) {
            if (tr.manual && tr.net == "out3v3") {
                manual_found = true;
                CHECK(tr.points.size() == 2);
                CHECK_NEAR(tr.points[0].x, 6e-3, 1e-12);
                CHECK_NEAR(tr.points[1].y, 7e-3, 1e-12);
            }
        }
        CHECK(manual_found);
        CHECK(net_connected(manual_board, "out3v3"));
        CHECK(net_connected(manual_board, "mid"));
    }

    /* ---- 3. Incremental reroute after moving one part ---- */
    {
        PcbBoard board = routed_small;
        size_t before_total = board.tracks.size();
        std::vector<PcbTrack> untouched_before;
        for (const PcbTrack& tr : board.tracks) {
            if (tr.net == "out3v3") {
                untouched_before.push_back(tr);
            }
        }
        CHECK(!untouched_before.empty());
        double old_mid_len = 0.0;
        for (const PcbTrack& tr : board.tracks) {
            if (tr.net == "mid") {
                for (size_t i = 0; i + 1 < tr.points.size(); i++) {
                    old_mid_len += std::hypot(tr.points[i + 1].x - tr.points[i].x,
                                              tr.points[i + 1].y - tr.points[i].y);
                }
            }
        }
        PcbFootprint* r2 = vt_pcb_find_footprint_mut(board, "R2");
        CHECK(r2 != nullptr);
        if (r2 != nullptr) {
            r2->x_m = 19e-3;
            r2->y_m = 16e-3;
        }
        RouteOptions opts;
        RouteResult res;
        CHECK(vt_router_reroute(board, "R2", opts, res));
        CHECK(res.ok);
        CHECK(res.nets_total == 2);   /* mid and GND touch R2 */
        CHECK(res.nets_failed == 0);
        CHECK(net_connected(board, "mid"));
        CHECK(net_connected(board, "GND"));
        CHECK(net_connected(board, "out3v3"));
        /* out3v3 copper is untouched */
        std::vector<PcbTrack> untouched_after;
        for (const PcbTrack& tr : board.tracks) {
            if (tr.net == "out3v3") {
                untouched_after.push_back(tr);
            }
        }
        CHECK(untouched_after.size() == untouched_before.size());
        for (size_t i = 0; i < untouched_after.size() && i < untouched_before.size();
             i++) {
            CHECK(untouched_after[i].points.size() == untouched_before[i].points.size());
            for (size_t k = 0;
                 k < untouched_after[i].points.size() &&
                 k < untouched_before[i].points.size();
                 k++) {
                CHECK(same_point(untouched_after[i].points[k],
                                 untouched_before[i].points[k]));
            }
        }
        double new_mid_len = 0.0;
        for (const PcbTrack& tr : board.tracks) {
            if (tr.net == "mid") {
                for (size_t i = 0; i + 1 < tr.points.size(); i++) {
                    new_mid_len += std::hypot(tr.points[i + 1].x - tr.points[i].x,
                                              tr.points[i + 1].y - tr.points[i].y);
                }
            }
        }
        CHECK(new_mid_len != old_mid_len);
        CHECK(board.tracks.size() >= before_total - 4);
    }

    /* ---- 4. CAN sensor node: route, plane split and SI checks ---- */
    {
        PartsDb db4;
        ParseResult parsed;
        Netlist nl;
        PcbBoard board;
        CHECK(load_board(kCanNodeVtc, db4, parsed, nl, board));
        RouteOptions opts;
        RouteResult res;
        CHECK(vt_router_route(board, opts, res));
        CHECK(res.ok);
        CHECK(res.nets_failed == 0);
        /* VCC_5V, VCC_3V3, GND, adc_sense, U2.PWM0 and the LED net D1.A */
        CHECK(res.nets_total == 6);
        for (const RouteNetResult& nr : res.nets) {
            CHECK(nr.ok);
            CHECK(net_connected(board, nr.net));
        }
        /* GND ties its seven pads to the B.Cu plane with via-in-pad */
        int gnd_vias = 0;
        for (const PcbVia& v : board.vias) {
            if (v.net == "GND") {
                gnd_vias++;
            }
        }
        CHECK(gnd_vias == 7);

        SiReport si;
        SiOptions sopts = vt_si_default_options();
        vt_si_analyze(board, parsed, nl, sopts, si);
        CHECK(si.clearance_count == 0);
        CHECK(si.plane_split_count >= 1);
        bool split_found = false;
        bool vcc3_split = false;
        for (const SiViolation& v : si.violations) {
            if (v.kind == SiViolationKind::PlaneSplit && v.detail == "gnd_slot" &&
                v.other_net == "GND") {
                split_found = true;
                if (v.net == "VCC_3V3") {
                    vcc3_split = true;
                    /* crossing point lies inside the slot rectangle */
                    CHECK(v.x_m >= 28e-3 - 1e-9 && v.x_m <= 32e-3 + 1e-9);
                    CHECK(v.y_m >= 5e-3 - 1e-9 && v.y_m <= 33e-3 + 1e-9);
                }
            }
        }
        CHECK(split_found);
        CHECK(vcc3_split);
        /* every VCC_3V3 F.Cu trace that touches the slot is reported once */
        for (const SiViolation& v : si.violations) {
            if (v.kind == SiViolationKind::PlaneSplit) {
                CHECK(!v.message.empty());
                CHECK(v.rule == "plane_split");
            }
        }
        /* the 50 ohm target on adc_sense cannot hold for a 0.25 mm trace
           over 1.53 mm FR-4: the Z0 rule must flag it with real numbers */
        double expect_z0 = vt_si_z0(0.25e-3, 1.53e-3, 4.5);
        CHECK(expect_z0 > 0.0);
        CHECK(si.z0_count == 1);
        bool z0_found = false;
        for (const SiViolation& v : si.violations) {
            if (v.kind == SiViolationKind::Impedance && v.net == "adc_sense") {
                z0_found = true;
                CHECK_NEAR(v.measured, expect_z0, 1e-6);
                CHECK_NEAR(v.limit, 50.0, 1e-9);
            }
        }
        CHECK(z0_found);
        bool summary_has_adc = false;
        for (const SiNetSummary& s : si.nets) {
            if (s.net == "adc_sense") {
                summary_has_adc = true;
                CHECK(s.has_z0);
                CHECK_NEAR(s.z0_ohm, expect_z0, 1e-6);
                CHECK_NEAR(s.z0_target_ohm, 50.0, 1e-9);
            }
        }
        CHECK(summary_has_adc);
    }

    /* ---- 5. SI scanners on controlled synthetic geometry ---- */
    {
        /* two parallel traces: gap 0.35 mm, overlap 10 mm */
        PcbBoard board;
        board.w_m = 20e-3;
        board.h_m = 10e-3;
        board.tracks.push_back(
            make_track("sig_a", PcbLayer::F_Cu, 0.25e-3, 2e-3, 2e-3, 12e-3, 2e-3));
        board.tracks.push_back(
            make_track("sig_b", PcbLayer::F_Cu, 0.25e-3, 2e-3, 2.6e-3, 12e-3, 2.6e-3));
        double expected_db = vt_si_crosstalk_next_db(
            0.25e-3, 0.35e-3, 1.53e-3, 4.5, 10e-3, 1e-9);
        CHECK(expected_db < 0.0);

        ParseResult parsed;
        const char* vtc_xtalk =
            "circuit \"xtalk\" {\n"
            "    constraints {\n"
            "        net sig_a { high_speed: true, max_crosstalk_db: -40 }\n"
            "    }\n"
            "}\n";
        CHECK(vt_parse(vtc_xtalk, parsed));
        Netlist nl;
        SiReport si;
        vt_si_analyze(board, parsed, nl, vt_si_default_options(), si);
        CHECK(si.clearance_count == 0);
        CHECK(si.crosstalk_count == 1);
        bool xt_found = false;
        for (const SiViolation& v : si.violations) {
            if (v.kind == SiViolationKind::Crosstalk) {
                xt_found = true;
                CHECK(v.net == "sig_a");
                CHECK(v.other_net == "sig_b");
                CHECK(v.rule == "crosstalk");
                CHECK_NEAR(v.measured, expected_db, 1e-6);
                CHECK_NEAR(v.limit, -40.0, 1e-9);
                CHECK(v.measured > v.limit);
            }
        }
        CHECK(xt_found);
        for (const SiNetSummary& s : si.nets) {
            if (s.net == "sig_a" || s.net == "sig_b") {
                CHECK_NEAR(s.worst_crosstalk_db, expected_db, 1e-6);
            }
        }

        /* a loose limit lets the same pair pass */
        ParseResult parsed_ok;
        const char* vtc_ok =
            "circuit \"xtalk_ok\" {\n"
            "    constraints {\n"
            "        net sig_a { high_speed: true, max_crosstalk_db: -20 }\n"
            "    }\n"
            "}\n";
        CHECK(vt_parse(vtc_ok, parsed_ok));
        SiReport si_ok;
        vt_si_analyze(board, parsed_ok, nl, vt_si_default_options(), si_ok);
        CHECK(si_ok.crosstalk_count == 0);

        /* z0: target equal to the actual microstrip Z0 passes, 50 ohm fails */
        double z0 = vt_si_z0(0.25e-3, 1.53e-3, 4.5);
        char vtc_z0_ok[256];
        std::snprintf(vtc_z0_ok, sizeof(vtc_z0_ok),
                      "circuit \"z0_ok\" {\n"
                      "    constraints {\n"
                      "        net sig_a { z0_target: %.6fohm }\n"
                      "    }\n"
                      "}\n",
                      z0);
        ParseResult p_z0_ok;
        CHECK(vt_parse(vtc_z0_ok, p_z0_ok));
        SiReport si_z0_ok;
        vt_si_analyze(board, p_z0_ok, nl, vt_si_default_options(), si_z0_ok);
        CHECK(si_z0_ok.z0_count == 0);
        bool z0_summary = false;
        for (const SiNetSummary& s : si_z0_ok.nets) {
            if (s.net == "sig_a") {
                z0_summary = true;
                CHECK(s.has_z0);
                CHECK_NEAR(s.z0_ohm, z0, 1e-6);
                CHECK_NEAR(s.z0_target_ohm, z0, 1e-3);
            }
        }
        CHECK(z0_summary);

        /* clearance: 0.05 mm edge gap on 0.25 mm traces */
        PcbBoard board2;
        board2.w_m = 20e-3;
        board2.h_m = 10e-3;
        board2.tracks.push_back(
            make_track("sig_a", PcbLayer::F_Cu, 0.25e-3, 2e-3, 2e-3, 12e-3, 2e-3));
        board2.tracks.push_back(
            make_track("sig_d", PcbLayer::F_Cu, 0.25e-3, 2e-3, 2.3e-3, 12e-3, 2.3e-3));
        SiReport si_clr;
        vt_si_analyze(board2, parsed, nl, vt_si_default_options(), si_clr);
        CHECK(si_clr.clearance_count == 1);
        for (const SiViolation& v : si_clr.violations) {
            if (v.kind == SiViolationKind::Clearance) {
                CHECK_NEAR(v.measured, 0.05e-3, 1e-9);
                CHECK_NEAR(v.limit, 0.2e-3, 1e-12);
                CHECK((v.net == "sig_a" && v.other_net == "sig_d") ||
                      (v.net == "sig_d" && v.other_net == "sig_a"));
            }
        }

        /* plane split geometry: a trace through the slot is flagged at the
           slot centre, a clear trace is not */
        PcbBoard board3;
        board3.w_m = 20e-3;
        board3.h_m = 10e-3;
        PcbPlane pl;
        pl.net = "GND";
        pl.layer = PcbLayer::B_Cu;
        board3.planes.push_back(pl);
        PcbKeepout ko;
        ko.name = "slot";
        ko.layer = PcbLayer::B_Cu;
        ko.rect = PcbRect(7e-3, 2e-3, 3e-3, 8e-3);
        board3.keepouts.push_back(ko);
        board3.tracks.push_back(
            make_track("sig_x", PcbLayer::F_Cu, 0.25e-3, 2e-3, 5e-3, 12e-3, 5e-3));
        board3.tracks.push_back(
            make_track("sig_y", PcbLayer::F_Cu, 0.25e-3, 2e-3, 0.5e-3, 12e-3, 0.5e-3));
        SiReport si_split;
        vt_si_analyze(board3, parsed, nl, vt_si_default_options(), si_split);
        CHECK(si_split.plane_split_count == 1);
        for (const SiViolation& v : si_split.violations) {
            if (v.kind == SiViolationKind::PlaneSplit) {
                CHECK(v.net == "sig_x");
                CHECK(v.other_net == "GND");
                CHECK(v.detail == "slot");
                CHECK_NEAR(v.x_m, 8.5e-3, 1e-9);
                CHECK_NEAR(v.y_m, 5.0e-3, 1e-9);
            }
        }
    }

    /* ---- 6. KiCad, Gerber, Excellon, BOM/CPL and CSV exports ---- */
    {
        PartsDb db6;
        ParseResult parsed;
        Netlist nl;
        PcbBoard board;
        CHECK(load_board(kCanNodeVtc, db6, parsed, nl, board));
        RouteOptions opts;
        RouteResult res;
        CHECK(vt_router_route(board, opts, res));
        CHECK(res.ok);

        ExportOptions eopts;
        eopts.project = "can_sensor_node";
        eopts.out_dir = "out";
        eopts.matlab_dir = std::string(VT_SOURCE_DIR) + "/matlab";
        ExportResult er;
        std::string err;
        CHECK(vt_export_all(board, parsed, nl, db6, eopts, er, err));
        if (!err.empty()) {
            std::printf("export error: %s\n", err.c_str());
        }
        std::string base = std::string("out/can_sensor_node/");
        CHECK(file_exists(base + "pcb/can_sensor_node.kicad_pcb"));
        CHECK(file_exists(base + "pcb/can_sensor_node.kicad_sch"));
        CHECK(file_exists(base + "pcb/gerbers/F.Cu.gtl"));
        CHECK(file_exists(base + "pcb/gerbers/B.Cu.gbl"));
        CHECK(file_exists(base + "pcb/gerbers/Edge.Cuts.gm1"));
        CHECK(file_exists(base + "pcb/gerbers/F.SilkS.gto"));
        CHECK(file_exists(base + "pcb/gerbers/can_sensor_node.drl"));
        CHECK(file_exists(base + "pcb/bom.csv"));
        CHECK(file_exists(base + "pcb/cpl.csv"));
        CHECK(file_exists(base + "matlab/analyze_veritrace.m"));
        CHECK(file_exists(base + "matlab/verify_analytical.m"));
        CHECK(er.files.size() == 11);

        /* --- KiCad board --- */
        std::string pcb = read_file(base + "pcb/can_sensor_node.kicad_pcb");
        CHECK(!pcb.empty());
        CHECK(sexpr_balanced(pcb));
        CHECK(pcb.find("(kicad_pcb") == 0);
        CHECK(pcb.find("(version 20241229)") != std::string::npos);
        CHECK(pcb.find("(generator \"vtrace\")") != std::string::npos);
        CHECK(count_substr(pcb, "(footprint ") == 10);
        CHECK(pcb.find("(net 0 \"\")") != std::string::npos);
        CHECK(pcb.find("(net_name \"GND\")") != std::string::npos);
        CHECK(pcb.find("(layer \"Edge.Cuts\")") != std::string::npos);
        CHECK(pcb.find("(layer \"B.Cu\")") != std::string::npos);
        size_t segment_count = count_substr(pcb, "(segment (start ");
        size_t expected_segments = 0;
        for (const PcbTrack& tr : board.tracks) {
            if (tr.points.size() >= 2) {
                expected_segments += tr.points.size() - 1;
            }
        }
        CHECK(segment_count == expected_segments);
        CHECK(segment_count > 0);
        CHECK(count_substr(pcb, "(via (at ") == board.vias.size());
        CHECK(pcb.find("(keepout (tracks not_allowed)") != std::string::npos);
        CHECK(pcb.find("(name \"gnd_slot\")") != std::string::npos);
        CHECK(pcb.find("(attr smd)") != std::string::npos);
        CHECK(pcb.find("(pad \"VIN\" smd rect") != std::string::npos);
        CHECK(pcb.find("(property \"Reference\" \"U1\"") != std::string::npos);

        /* --- KiCad schematic --- */
        std::string sch = read_file(base + "pcb/can_sensor_node.kicad_sch");
        CHECK(!sch.empty());
        CHECK(sexpr_balanced(sch));
        CHECK(sch.find("(kicad_sch") == 0);
        CHECK(sch.find("(version 20250114)") != std::string::npos);
        CHECK(sch.find("(lib_symbols") != std::string::npos);
        CHECK(sch.find("(symbol \"vtrace:AMS1117-3.3\"") != std::string::npos);
        CHECK(sch.find("(lib_id \"vtrace:AMS1117-3.3\")") != std::string::npos);
        CHECK(count_substr(sch, "(lib_id ") == 10);
        CHECK(sch.find("(label \"adc_sense\"") != std::string::npos);
        CHECK(sch.find("(label \"GND\"") != std::string::npos);
        CHECK(sch.find("(sheet_instances") != std::string::npos);
        CHECK(sch.find("(reference \"R1\")") != std::string::npos);

        /* --- Gerber RS-274X --- */
        std::string gtl = read_file(base + "pcb/gerbers/F.Cu.gtl");
        std::string gbl = read_file(base + "pcb/gerbers/B.Cu.gbl");
        std::string gm1 = read_file(base + "pcb/gerbers/Edge.Cuts.gm1");
        std::string gto = read_file(base + "pcb/gerbers/F.SilkS.gto");
        for (const std::string* g : {&gtl, &gbl, &gm1, &gto}) {
            CHECK(g->find("%FSLAX46Y46*%") != std::string::npos);
            CHECK(g->find("%MOMM*%") != std::string::npos);
            CHECK(g->find("%ADD") != std::string::npos);
            CHECK(g->find("M02*") != std::string::npos);
            CHECK(g->size() > 40);
        }
        /* F.Cu carries pads, tracks and the U1 VOUT tab flash at (12, 10) mm */
        CHECK(gtl.find("%ADD") != std::string::npos);
        CHECK(gtl.find("D03*") != std::string::npos);
        CHECK(gtl.find("D01*") != std::string::npos);
        CHECK(gtl.find("%TF.FileFunction,Copper,L1,Top*%") != std::string::npos);
        CHECK(gtl.find("X0012000000Y0010000000D03*") != std::string::npos);
        /* B.Cu contains the GND plane pour and the cleared slot window */
        CHECK(gbl.find("%TF.FileFunction,Copper,L2,Bot*%") != std::string::npos);
        CHECK(gbl.find("G36*") != std::string::npos);
        CHECK(gbl.find("G37*") != std::string::npos);
        CHECK(gbl.find("%LPC*%") != std::string::npos);
        /* the slot rectangle clears x 28..32 mm, y 5..33 mm */
        CHECK(gbl.find("X0028000000Y0005000000D02*") != std::string::npos);
        CHECK(gbl.find("X0032000000Y0033000000D01*") != std::string::npos);
        /* Edge cuts: 60 x 40 mm outline */
        CHECK(gm1.find("%TF.FileFunction,Profile,NP*%") != std::string::npos);
        CHECK(gm1.find("X0060000000Y0040000000D01*") != std::string::npos);
        CHECK(gm1.find("X0000000000Y0000000000D02*") != std::string::npos);
        /* silkscreen: reference designator strokes present */
        CHECK(gto.find("%TF.FileFunction,Legend,Top*%") != std::string::npos);
        CHECK(gto.find("D03*") != std::string::npos);
        CHECK(count_substr(gto, "D01*") > 20);

        /* --- Excellon drill --- */
        std::string drl = read_file(base + "pcb/gerbers/can_sensor_node.drl");
        CHECK(drl.find("M48") == 0);
        CHECK(drl.find("METRIC,TZ") != std::string::npos);
        CHECK(drl.find("T1C0.300") != std::string::npos);
        CHECK(drl.find("\n%\n") != std::string::npos);
        CHECK(drl.find("M30") != std::string::npos);
        CHECK(count_substr(drl, "X") >= board.vias.size());

        /* --- BOM and CPL --- */
        std::string bom = read_file(base + "pcb/bom.csv");
        CHECK(bom.find("Value,Package,Part,Category,Quantity,References") == 0);
        CHECK(bom.find("10k,0603,resistor,resistor,1,R1") != std::string::npos);
        std::string cpl = read_file(base + "pcb/cpl.csv");
        CHECK(cpl.find("Designator,Mid X,Mid Y,Layer,Rotation") == 0);
        CHECK(cpl.find("U1,12.000,12.000,top,0.0") != std::string::npos);
        CHECK(cpl.find("R2,22.000,20.000,top,90.0") != std::string::npos);

        /* --- MATLAB script copies --- */
        std::string m1 = read_file(base + "matlab/analyze_veritrace.m");
        std::string m2 = read_file(base + "matlab/verify_analytical.m");
        CHECK(m1.find("function analyze_veritrace") != std::string::npos);
        CHECK(m2.find("function") != std::string::npos);

        /* --- simulation CSV exports --- */
        std::vector<double> freq = {1.0, 10.0, 100.0};
        std::vector<std::string> nets = {"out", "U2.PWM0"};
        std::vector<double> mag = {-6.02, -8.0, -12.0, -6.02, -8.0, -12.0};
        std::vector<double> ph = {0.0, -45.0, -90.0, 0.0, -30.0, -60.0};
        std::string csv_err;
        CHECK(vt_export_sim_ac_csv(base + "sim_ac.csv", freq, nets, mag, ph,
                                   csv_err));
        std::string ac = read_file(base + "sim_ac.csv");
        CHECK(ac.find("freq_hz,out_mag_db,out_phase_deg,U2_PWM0_mag_db,"
                      "U2_PWM0_phase_deg") == 0);
        CHECK(count_substr(ac, "\n") == 4);

        std::vector<double> time = {0.0, 1e-6, 2e-6};
        std::vector<double> volts = {0.0, 3.3, 1.65, 5.0, 0.0, 2.5};
        CHECK(vt_export_sim_tran_csv(base + "sim_tran.csv", time,
                                     std::vector<std::string>{"a", "b"}, volts,
                                     csv_err));
        std::string tr = read_file(base + "sim_tran.csv");
        CHECK(tr.find("time_s,a_v,b_v") == 0);
        CHECK(tr.find("1e-06,1.65,5\n") != std::string::npos);

        ThermalField tf;
        tf.nx = 3;
        tf.ny = 2;
        tf.cell_m = 1e-3;
        tf.temp_c = {25.0, 26.0, 27.0, 28.0, 29.0, 30.0};
        CHECK(vt_export_thermal_csv(base + "thermal_grid.csv", tf, csv_err));
        std::string th = read_file(base + "thermal_grid.csv");
        CHECK(th.find("x_m,y_m,temp_c\n") == 0);
        CHECK(th.find("0,0,25\n") != std::string::npos);
        CHECK(th.find("0.002,0.001,30\n") != std::string::npos);
        CHECK(count_substr(th, "\n") == 7);

        /* error paths fail loudly */
        CHECK(!vt_export_sim_ac_csv(base + "bad.csv", freq, nets,
                                    std::vector<double>{1.0}, ph, csv_err));
        CHECK(!csv_err.empty());
    }

    if (g_failures == 0) {
        std::printf("test_pcb_si_export: all checks passed\n");
        return 0;
    }
    std::printf("test_pcb_si_export: %d failures\n", g_failures);
    return 1;
}
