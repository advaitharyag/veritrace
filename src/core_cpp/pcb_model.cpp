#include "pcb_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>

namespace vtrace {

namespace {

const double kMm = 1.0e-3;
const double kPi = 3.14159265358979323846;

struct PinNet {
    std::string pin;
    std::string net;
};

struct ChipSpec {
    const char* name;
    double body_w;
    double body_h;
    double pad_dx;
    double pad_w;
    double pad_h;
};

/* Two-terminal chip footprints in millimetres. */
const ChipSpec kChips[] = {
    {"0402", 1.0, 0.5, 0.48, 0.55, 0.60},
    {"0603", 1.6, 0.8, 0.75, 0.90, 0.95},
    {"0805", 2.0, 1.25, 1.00, 1.05, 1.45},
    {"1206", 3.2, 1.6, 1.50, 1.20, 1.80},
    {"SOD-123", 2.7, 1.6, 1.40, 1.00, 1.20},
};

std::string format_passive_value(double v, const std::string& category) {
    double base = 1.0;
    const char* suffix = "";
    if (category == "resistor") {
        if (std::fabs(v) >= 1e9) {
            base = 1e9;
            suffix = "G";
        } else if (std::fabs(v) >= 1e6) {
            base = 1e6;
            suffix = "M";
        } else if (std::fabs(v) >= 1e3) {
            base = 1e3;
            suffix = "k";
        }
    } else if (category == "capacitor") {
        if (std::fabs(v) >= 1e-3) {
            base = 1e-3;
            suffix = "mF";
        } else if (std::fabs(v) >= 1e-6) {
            base = 1e-6;
            suffix = "uF";
        } else if (std::fabs(v) >= 1e-9) {
            base = 1e-9;
            suffix = "nF";
        } else {
            base = 1e-12;
            suffix = "pF";
        }
    } else if (category == "inductor") {
        if (std::fabs(v) >= 1e-3) {
            base = 1e-3;
            suffix = "mH";
        } else if (std::fabs(v) >= 1e-6) {
            base = 1e-6;
            suffix = "uH";
        } else {
            base = 1e-9;
            suffix = "nH";
        }
    } else {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.4g", v);
        return buf;
    }
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%.3g%s", v / base, suffix);
    return buf;
}

void add_pad(PcbFootprint& fp, const std::string& pin, const std::string& net,
             double dx_mm, double dy_mm, double w_mm, double h_mm, bool round) {
    PcbPad p;
    p.pin = pin;
    p.net = net;
    p.dx_m = dx_mm * kMm;
    p.dy_m = dy_mm * kMm;
    p.w_m = w_mm * kMm;
    p.h_m = h_mm * kMm;
    p.round = round;
    p.layer = PcbLayer::F_Cu;
    fp.pads.push_back(p);
}

/* Two-column package layout: the first half of the pins runs down the
   left side, the second half runs up the right side (QFP/SOIC order). */
void layout_two_sided(PcbFootprint& fp, const std::vector<PinNet>& pins,
                      double body_w, double body_h, double pitch,
                      double pad_w, double pad_h) {
    fp.body_w_m = body_w * kMm;
    fp.body_h_m = body_h * kMm;
    size_t n = pins.size();
    size_t left = (n + 1) / 2;
    size_t right = n - left;
    double px = body_w * 0.5 + pad_w * 0.5 - 0.15;
    for (size_t i = 0; i < left; i++) {
        double y = ((double)i - (double)(left - 1) * 0.5) * pitch;
        add_pad(fp, pins[i].pin, pins[i].net, -px, y, pad_w, pad_h, false);
    }
    for (size_t j = 0; j < right; j++) {
        double y = ((double)(right - 1 - j) - (double)(right - 1) * 0.5) * pitch;
        add_pad(fp, pins[left + j].pin, pins[left + j].net, px, y, pad_w, pad_h,
                false);
    }
}

void build_package_geometry(PcbFootprint& fp, const std::vector<PinNet>& pins) {
    const std::string& pkg = fp.package;

    for (const ChipSpec& cs : kChips) {
        if (pkg == cs.name) {
            fp.body_w_m = cs.body_w * kMm;
            fp.body_h_m = cs.body_h * kMm;
            for (size_t i = 0; i < pins.size() && i < 2; i++) {
                double x = (i == 0) ? -cs.pad_dx : cs.pad_dx;
                add_pad(fp, pins[i].pin, pins[i].net, x, 0.0, cs.pad_w, cs.pad_h,
                        false);
            }
            return;
        }
    }

    if (pkg == "SOT-23") {
        static const double kPos[3][2] = {
            {-1.1, -0.95}, {1.1, 0.0}, {-1.1, 0.95}};
        fp.body_w_m = 2.9 * kMm;
        fp.body_h_m = 1.3 * kMm;
        for (size_t i = 0; i < pins.size() && i < 3; i++) {
            add_pad(fp, pins[i].pin, pins[i].net, kPos[i][0], kPos[i][1], 0.9,
                    0.8, false);
        }
        return;
    }

    if (pkg == "SOT-223") {
        fp.body_w_m = 6.5 * kMm;
        fp.body_h_m = 3.5 * kMm;
        for (size_t i = 0; i < pins.size(); i++) {
            const std::string& pin = pins[i].pin;
            if (pin == "VOUT") {
                add_pad(fp, pin, pins[i].net, 0.0, -2.0, 3.0, 1.5, false);
            } else if (pin == "VIN") {
                add_pad(fp, pin, pins[i].net, 2.3, 2.0, 1.0, 1.5, false);
            } else if (pin == "GND") {
                add_pad(fp, pin, pins[i].net, -2.3, 2.0, 1.0, 1.5, false);
            } else if (i == 0) {
                add_pad(fp, pin, pins[i].net, -2.3, 2.0, 1.0, 1.5, false);
            } else if (i == 1) {
                add_pad(fp, pin, pins[i].net, 0.0, -2.0, 3.0, 1.5, false);
            } else {
                add_pad(fp, pin, pins[i].net, 2.3, 2.0, 1.0, 1.5, false);
            }
        }
        return;
    }

    if (pkg == "SOIC-8") {
        layout_two_sided(fp, pins, 5.0, 4.0, 1.27, 1.5, 0.6);
        return;
    }
    if (pkg == "LQFP-64") {
        layout_two_sided(fp, pins, 10.0, 10.0, 1.0, 1.5, 0.5);
        return;
    }
    if (pkg == "ESP32-MODULE") {
        layout_two_sided(fp, pins, 13.0, 9.0, 1.5, 2.0, 0.9);
        return;
    }
    if (pkg == "USB-C") {
        fp.body_w_m = 9.0 * kMm;
        fp.body_h_m = 7.5 * kMm;
        size_t n = pins.size();
        for (size_t i = 0; i < n; i++) {
            double x = ((double)i - (double)(n - 1) * 0.5) * 1.2;
            add_pad(fp, pins[i].pin, pins[i].net, x, 3.0, 0.6, 1.4, false);
        }
        return;
    }
    if (pkg == "TP") {
        fp.body_w_m = 1.0 * kMm;
        fp.body_h_m = 1.0 * kMm;
        if (!pins.empty()) {
            add_pad(fp, pins[0].pin, pins[0].net, 0.0, 0.0, 1.0, 1.0, true);
        }
        return;
    }

    if (pins.size() <= 2) {
        ChipSpec cs = kChips[1];
        fp.package = cs.name;
        fp.body_w_m = cs.body_w * kMm;
        fp.body_h_m = cs.body_h * kMm;
        for (size_t i = 0; i < pins.size(); i++) {
            double x = (i == 0) ? -cs.pad_dx : cs.pad_dx;
            add_pad(fp, pins[i].pin, pins[i].net, x, 0.0, cs.pad_w, cs.pad_h,
                    false);
        }
        return;
    }
    fp.package = "SOIC-8";
    layout_two_sided(fp, pins, 5.0, 4.0, 1.27, 1.5, 0.6);
}

std::string pick_package(const NetlistComp& c) {
    auto it = c.str_attrs.find("pkg");
    if (it != c.str_attrs.end() && !it->second.empty()) {
        return it->second;
    }
    if (c.category == "resistor" || c.category == "capacitor" ||
        c.category == "inductor" || c.category == "led") {
        return "0603";
    }
    if (c.category == "diode") {
        return "SOD-123";
    }
    if (c.category == "mosfet") {
        return "SOT-23";
    }
    if (c.category == "testpoint") {
        return "TP";
    }
    if (c.category == "connector") {
        return "USB-C";
    }
    if (c.part_name == "AMS1117-3.3") {
        return "SOT-223";
    }
    if (c.part_name == "MCU_CORTEX_M4") {
        return "LQFP-64";
    }
    if (c.part_name == "ESP32-C6-MINI") {
        return "ESP32-MODULE";
    }
    return "SOIC-8";
}

const BoardPlace* find_place(const BoardSpec& bs, const std::string& ref) {
    for (const BoardPlace& p : bs.places) {
        if (p.ref == ref) {
            return &p;
        }
    }
    return nullptr;
}

}  /* namespace */

const char* pcb_layer_name(PcbLayer layer) {
    switch (layer) {
        case PcbLayer::F_Cu: return "F.Cu";
        case PcbLayer::In1_Cu: return "In1.Cu";
        case PcbLayer::In2_Cu: return "In2.Cu";
        case PcbLayer::B_Cu: return "B.Cu";
    }
    return "F.Cu";
}

bool pcb_parse_layer(const std::string& text, PcbLayer& out) {
    if (text == "F.Cu") {
        out = PcbLayer::F_Cu;
        return true;
    }
    if (text == "B.Cu") {
        out = PcbLayer::B_Cu;
        return true;
    }
    if (text == "In1.Cu") {
        out = PcbLayer::In1_Cu;
        return true;
    }
    if (text == "In2.Cu") {
        out = PcbLayer::In2_Cu;
        return true;
    }
    return false;
}

bool vt_build_pcb(const ParseResult& parsed, const Netlist& nl,
                  const PartsDb& db, PcbBoard& out, std::string& err) {
    out = PcbBoard();
    err.clear();
    const BoardSpec& bs = parsed.circuit.board;
    if (!bs.has_size || bs.size_w_m <= 0.0 || bs.size_h_m <= 0.0) {
        err = "board block with a positive size is required";
        return false;
    }
    out.w_m = bs.size_w_m;
    out.h_m = bs.size_h_m;

    if (bs.has_stackup) {
        out.stackup.name = bs.stackup.name;
        if (bs.stackup.er > 1.0) {
            out.stackup.er = bs.stackup.er;
        }
        if (bs.stackup.copper_m > 0.0) {
            out.stackup.copper_m = bs.stackup.copper_m;
        }
        if (bs.stackup.dielectric_m > 0.0) {
            out.stackup.dielectric_m = bs.stackup.dielectric_m;
        }
        int layers = std::atoi(bs.stackup.name.c_str());
        out.stackup.copper_layers = (layers == 4) ? 4 : 2;
    }
    out.stackup.thickness_m = out.stackup.dielectric_m +
                              out.stackup.copper_m * out.stackup.copper_layers;

    if (bs.has_route) {
        if (bs.route.width_m > 0.0) {
            out.route_width_m = bs.route.width_m;
        }
        if (bs.route.clearance_m > 0.0) {
            out.route_clearance_m = bs.route.clearance_m;
        }
    }

    for (const BoardPlane& bp : bs.planes) {
        PcbLayer layer = PcbLayer::F_Cu;
        if (!pcb_parse_layer(bp.layer, layer)) {
            err = "unknown plane layer '" + bp.layer + "'";
            return false;
        }
        PcbPlane p;
        p.net = bp.net;
        p.layer = layer;
        out.planes.push_back(p);
    }

    for (const BoardKeepout& bk : bs.keepouts) {
        PcbLayer layer = PcbLayer::F_Cu;
        if (!pcb_parse_layer(bk.layer, layer)) {
            err = "unknown keepout layer '" + bk.layer + "' for " + bk.name;
            return false;
        }
        if (!(bk.w_m > 0.0) || !(bk.h_m > 0.0)) {
            err = "keepout '" + bk.name + "' must have a positive size";
            return false;
        }
        PcbKeepout k;
        k.name = bk.name;
        k.layer = layer;
        k.rect = PcbRect(bk.x_m, bk.y_m, bk.w_m, bk.h_m);
        out.keepouts.push_back(k);
    }

    std::map<std::string, std::string> pin_net;
    for (const NetlistPin& p : nl.pins) {
        pin_net[p.ref + "." + p.pin] = p.net;
    }

    for (const NetlistComp& c : nl.comps) {
        PcbFootprint fp;
        fp.ref = c.ref;
        fp.category = c.category;
        fp.package = pick_package(c);
        std::vector<PinNet> pins;
        if (c.is_passive) {
            fp.part_name = c.category;
            fp.value_text = format_passive_value(c.value, c.category);
            PinNet p1;
            p1.pin = "1";
            p1.net = c.net_a;
            pins.push_back(p1);
            PinNet p2;
            p2.pin = "2";
            p2.net = c.net_b;
            pins.push_back(p2);
        } else {
            fp.part_name = c.part_name;
            fp.value_text = c.part_name;
            const PartDef* pd = db.find(c.part_name);
            if (pd != nullptr) {
                for (const PinDef& p : pd->pins) {
                    PinNet pn;
                    pn.pin = p.name;
                    auto it = pin_net.find(c.ref + "." + p.name);
                    if (it != pin_net.end()) {
                        pn.net = it->second;
                    }
                    pins.push_back(pn);
                }
            }
        }
        build_package_geometry(fp, pins);

        const BoardPlace* pl = find_place(bs, c.ref);
        if (pl != nullptr) {
            fp.has_place = true;
            fp.x_m = pl->x_mm;
            fp.y_m = pl->y_mm;
            fp.rot_deg = pl->rot_deg;
        }
        out.footprints.push_back(fp);
    }
    return true;
}

const PcbFootprint* vt_pcb_find_footprint(const PcbBoard& board,
                                          const std::string& ref) {
    for (const PcbFootprint& fp : board.footprints) {
        if (fp.ref == ref) {
            return &fp;
        }
    }
    return nullptr;
}

PcbFootprint* vt_pcb_find_footprint_mut(PcbBoard& board,
                                        const std::string& ref) {
    for (PcbFootprint& fp : board.footprints) {
        if (fp.ref == ref) {
            return &fp;
        }
    }
    return nullptr;
}

PcbPoint vt_pcb_rotate(PcbPoint local, double rot_deg) {
    double a = rot_deg * kPi / 180.0;
    double c = std::cos(a);
    double s = std::sin(a);
    /* counter-clockwise on screen with x right and y down */
    return PcbPoint(local.x * c + local.y * s, -local.x * s + local.y * c);
}

PcbPoint vt_pcb_pad_world(const PcbFootprint& fp, const PcbPad& pad) {
    PcbPoint r = vt_pcb_rotate(PcbPoint(pad.dx_m, pad.dy_m), fp.rot_deg);
    return PcbPoint(fp.x_m + r.x, fp.y_m + r.y);
}

double vt_pcb_pad_dist(const PcbFootprint& fp, const PcbPad& pad, PcbPoint p) {
    PcbPoint rel(p.x - fp.x_m, p.y - fp.y_m);
    /* inverse of the rotation used by vt_pcb_rotate */
    double a = fp.rot_deg * kPi / 180.0;
    double c = std::cos(a);
    double s = std::sin(a);
    PcbPoint l(rel.x * c - rel.y * s, rel.x * s + rel.y * c);
    double dx = std::fabs(l.x - pad.dx_m);
    double dy = std::fabs(l.y - pad.dy_m);
    if (pad.round) {
        double d = std::hypot(dx, dy) - 0.5 * pad.w_m;
        return d > 0.0 ? d : 0.0;
    }
    double ex = dx - 0.5 * pad.w_m;
    double ey = dy - 0.5 * pad.h_m;
    if (ex < 0.0) {
        ex = 0.0;
    }
    if (ey < 0.0) {
        ey = 0.0;
    }
    return std::hypot(ex, ey);
}

double vt_geom_point_seg_dist(PcbPoint p, PcbPoint a, PcbPoint b) {
    double dx = b.x - a.x;
    double dy = b.y - a.y;
    double len2 = dx * dx + dy * dy;
    if (len2 <= 0.0) {
        return std::hypot(p.x - a.x, p.y - a.y);
    }
    double t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
    if (t < 0.0) {
        t = 0.0;
    }
    if (t > 1.0) {
        t = 1.0;
    }
    return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

bool vt_geom_segs_intersect(PcbPoint a1, PcbPoint a2, PcbPoint b1,
                            PcbPoint b2, PcbPoint* at) {
    double rx = a2.x - a1.x;
    double ry = a2.y - a1.y;
    double sx = b2.x - b1.x;
    double sy = b2.y - b1.y;
    double denom = rx * sy - ry * sx;
    double qx = b1.x - a1.x;
    double qy = b1.y - a1.y;
    if (std::fabs(denom) > 1e-30) {
        double t = (qx * sy - qy * sx) / denom;
        double u = (qx * ry - qy * rx) / denom;
        if (t >= -1e-12 && t <= 1.0 + 1e-12 && u >= -1e-12 && u <= 1.0 + 1e-12) {
            if (at != nullptr) {
                *at = PcbPoint(a1.x + t * rx, a1.y + t * ry);
            }
            return true;
        }
        return false;
    }
    if (vt_geom_point_seg_dist(b1, a1, a2) <= 1e-12 ||
        vt_geom_point_seg_dist(b2, a1, a2) <= 1e-12 ||
        vt_geom_point_seg_dist(a1, b1, b2) <= 1e-12 ||
        vt_geom_point_seg_dist(a2, b1, b2) <= 1e-12) {
        if (at != nullptr) {
            *at = b1;
        }
        return true;
    }
    return false;
}

double vt_geom_seg_seg_dist(PcbPoint a1, PcbPoint a2, PcbPoint b1,
                            PcbPoint b2) {
    if (vt_geom_segs_intersect(a1, a2, b1, b2, nullptr)) {
        return 0.0;
    }
    double d = vt_geom_point_seg_dist(a1, b1, b2);
    d = std::min(d, vt_geom_point_seg_dist(a2, b1, b2));
    d = std::min(d, vt_geom_point_seg_dist(b1, a1, a2));
    d = std::min(d, vt_geom_point_seg_dist(b2, a1, a2));
    return d;
}

bool vt_geom_clip_seg_rect(PcbPoint a, PcbPoint b, const PcbRect& r,
                           PcbPoint* enter, PcbPoint* leave) {
    double x0 = r.x;
    double x1 = r.x + r.w;
    double y0 = r.y;
    double y1 = r.y + r.h;
    double dx = b.x - a.x;
    double dy = b.y - a.y;
    double t0 = 0.0;
    double t1 = 1.0;
    const double p[4] = {-dx, dx, -dy, dy};
    const double q[4] = {a.x - x0, x1 - a.x, a.y - y0, y1 - a.y};
    for (int i = 0; i < 4; i++) {
        if (p[i] == 0.0) {
            if (q[i] < 0.0) {
                return false;
            }
        } else {
            double t = q[i] / p[i];
            if (p[i] < 0.0) {
                if (t > t1) {
                    return false;
                }
                if (t > t0) {
                    t0 = t;
                }
            } else {
                if (t < t0) {
                    return false;
                }
                if (t < t1) {
                    t1 = t;
                }
            }
        }
    }
    if (t0 > t1) {
        return false;
    }
    if (enter != nullptr) {
        *enter = PcbPoint(a.x + t0 * dx, a.y + t0 * dy);
    }
    if (leave != nullptr) {
        *leave = PcbPoint(a.x + t1 * dx, a.y + t1 * dy);
    }
    return true;
}

bool vt_geom_seg_rect_intersect(PcbPoint a, PcbPoint b, const PcbRect& r) {
    return vt_geom_clip_seg_rect(a, b, r, nullptr, nullptr);
}

double vt_geom_point_rect_dist(PcbPoint p, const PcbRect& r) {
    double dx = 0.0;
    double dy = 0.0;
    if (p.x < r.x) {
        dx = r.x - p.x;
    } else if (p.x > r.x + r.w) {
        dx = p.x - (r.x + r.w);
    }
    if (p.y < r.y) {
        dy = r.y - p.y;
    } else if (p.y > r.y + r.h) {
        dy = p.y - (r.y + r.h);
    }
    return std::hypot(dx, dy);
}

}  /* namespace vtrace */
