#ifndef VTRACE_CORE_PCB_MODEL_HPP
#define VTRACE_CORE_PCB_MODEL_HPP

#include "netlist.hpp"
#include "parser.hpp"
#include "parts_db.hpp"

#include <string>
#include <vector>

namespace vtrace {

enum class PcbLayer { F_Cu = 0, In1_Cu = 1, In2_Cu = 2, B_Cu = 3 };

const char* pcb_layer_name(PcbLayer layer);
bool pcb_parse_layer(const std::string& text, PcbLayer& out);

struct PcbPoint {
    double x;
    double y;
    PcbPoint() : x(0.0), y(0.0) {}
    PcbPoint(double x_, double y_) : x(x_), y(y_) {}
};

struct PcbRect {
    double x;
    double y;
    double w;
    double h;
    PcbRect() : x(0.0), y(0.0), w(0.0), h(0.0) {}
    PcbRect(double x_, double y_, double w_, double h_)
        : x(x_), y(y_), w(w_), h(h_) {}
};

struct PcbPad {
    std::string pin;        /* pin id: "1", "VIN", ... */
    std::string net;        /* net name; empty when unconnected */
    double dx_m;            /* offset from the footprint origin, unrotated */
    double dy_m;
    double w_m;             /* copper size */
    double h_m;
    bool round;             /* circular pad when true */
    PcbLayer layer;         /* SMD pads sit on F.Cu */

    PcbPad()
        : dx_m(0.0), dy_m(0.0), w_m(0.0), h_m(0.0), round(false),
          layer(PcbLayer::F_Cu) {}
};

struct PcbFootprint {
    std::string ref;
    std::string part_name;  /* part name, or passive category */
    std::string value_text; /* "10k", "100nF", or the part name */
    std::string package;    /* 0603, SOT-23, SOIC-8, ... */
    std::string category;   /* resistor, ic, led, ... */
    double x_m;
    double y_m;
    double rot_deg;
    double body_w_m;
    double body_h_m;
    bool has_place;         /* placed by a board place statement */
    std::vector<PcbPad> pads;

    PcbFootprint()
        : x_m(0.0), y_m(0.0), rot_deg(0.0), body_w_m(0.0), body_h_m(0.0),
          has_place(false) {}
};

struct PcbTrack {
    std::string net;
    PcbLayer layer;
    double width_m;
    std::vector<PcbPoint> points;
    bool manual;            /* preserved by the autorouter */
    PcbTrack() : layer(PcbLayer::F_Cu), width_m(0.0), manual(false) {}
};

struct PcbVia {
    std::string net;
    double x_m;
    double y_m;
    double d_m;
    double drill_m;
    bool manual;            /* preserved by the autorouter */
    PcbVia()
        : x_m(0.0), y_m(0.0), d_m(0.6e-3), drill_m(0.3e-3), manual(false) {}
};

struct PcbKeepout {
    std::string name;
    PcbLayer layer;
    PcbRect rect;
};

struct PcbPlane {
    std::string net;
    PcbLayer layer;
};

struct PcbStackup {
    std::string name;
    double er;
    double copper_m;
    double dielectric_m;
    int copper_layers;
    double thickness_m;
    PcbStackup()
        : er(4.5), copper_m(35e-6), dielectric_m(1.53e-3), copper_layers(2),
          thickness_m(1.6e-3) {}
};

struct PcbBoard {
    double w_m;
    double h_m;
    PcbStackup stackup;
    std::vector<PcbFootprint> footprints;
    std::vector<PcbTrack> tracks;
    std::vector<PcbVia> vias;
    std::vector<PcbPlane> planes;
    std::vector<PcbKeepout> keepouts;
    double route_width_m;
    double route_clearance_m;

    PcbBoard()
        : w_m(0.0), h_m(0.0), route_width_m(0.25e-3),
          route_clearance_m(0.2e-3) {}
};

/* Builds the board model from the parsed board block and the resolved
   netlist: stackup, footprints with pad geometry from the package and the
   parts library pin tables, placement, planes, keepouts and routing rules. */
bool vt_build_pcb(const ParseResult& parsed, const Netlist& nl,
                  const PartsDb& db, PcbBoard& out, std::string& err);

const PcbFootprint* vt_pcb_find_footprint(const PcbBoard& board,
                                          const std::string& ref);
PcbFootprint* vt_pcb_find_footprint_mut(PcbBoard& board,
                                        const std::string& ref);

/* Rotates a footprint-local offset by rot_deg using the KiCad convention
   (x right, y down, positive rotation counter-clockwise on screen). */
PcbPoint vt_pcb_rotate(PcbPoint local, double rot_deg);

/* World position of a pad centre after placement and rotation. */
PcbPoint vt_pcb_pad_world(const PcbFootprint& fp, const PcbPad& pad);

/* Smallest distance from a world point to the copper of a pad. */
double vt_pcb_pad_dist(const PcbFootprint& fp, const PcbPad& pad, PcbPoint p);

/* 2D geometry helpers, all in metres. */
double vt_geom_point_seg_dist(PcbPoint p, PcbPoint a, PcbPoint b);
bool vt_geom_segs_intersect(PcbPoint a1, PcbPoint a2, PcbPoint b1,
                            PcbPoint b2, PcbPoint* at);
double vt_geom_seg_seg_dist(PcbPoint a1, PcbPoint a2, PcbPoint b1,
                            PcbPoint b2);
bool vt_geom_clip_seg_rect(PcbPoint a, PcbPoint b, const PcbRect& r,
                           PcbPoint* enter, PcbPoint* leave);
bool vt_geom_seg_rect_intersect(PcbPoint a, PcbPoint b, const PcbRect& r);
double vt_geom_point_rect_dist(PcbPoint p, const PcbRect& r);

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_PCB_MODEL_HPP */
