#include "si_xray.hpp"

#include "si_math.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <utility>

namespace vtrace {

namespace {

const double kPi = 3.14159265358979323846;
const double kDefaultHighSpeedXtalkDb = -30.0;
const double kNoCouplingDb = -200.0;
const double kEps = 1e-9;

struct NetRule {
    bool has_z0;
    double z0_target;
    bool has_xtalk;
    double max_xtalk_db;
    bool high_speed;
    int line;

    NetRule()
        : has_z0(false), z0_target(0.0), has_xtalk(false), max_xtalk_db(0.0),
          high_speed(false), line(0) {}
};

struct PairWorst {
    double db;
    double gap;
    double length;
    double x;
    double y;
    PcbLayer layer;

    PairWorst() : db(0.0), gap(0.0), length(0.0), x(0.0), y(0.0),
                  layer(PcbLayer::F_Cu) {}
};

std::string fmt_mm(double m) {
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%.3f mm", m * 1000.0);
    return buf;
}

std::string fmt_num(double v, int prec) {
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%.*g", prec, v);
    return buf;
}

std::string resolve_net(const Netlist& nl, const std::string& name) {
    std::size_t dot = name.find('.');
    if (dot != std::string::npos) {
        std::string ref = name.substr(0, dot);
        std::string pin = name.substr(dot + 1);
        for (const NetlistPin& p : nl.pins) {
            if (p.ref == ref && p.pin == pin) {
                return p.net;
            }
        }
    }
    return name;
}

double cross2(PcbPoint o, PcbPoint a, PcbPoint b) {
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

bool point_in_poly(PcbPoint p, const PcbPoint* poly, int n) {
    bool pos = false;
    bool neg = false;
    for (int i = 0; i < n; i++) {
        PcbPoint a = poly[i];
        PcbPoint b = poly[(i + 1) % n];
        double c = cross2(a, b, p);
        if (c > 1e-15) {
            pos = true;
        } else if (c < -1e-15) {
            neg = true;
        }
        if (pos && neg) {
            return false;
        }
    }
    return true;
}

double poly_poly_dist(const PcbPoint* pa, int na, const PcbPoint* pb, int nb) {
    for (int i = 0; i < na; i++) {
        if (point_in_poly(pa[i], pb, nb)) {
            return 0.0;
        }
    }
    for (int i = 0; i < nb; i++) {
        if (point_in_poly(pb[i], pa, na)) {
            return 0.0;
        }
    }
    double d = 1e30;
    for (int i = 0; i < na; i++) {
        PcbPoint a0 = pa[i];
        PcbPoint a1 = pa[(i + 1) % na];
        for (int j = 0; j < nb; j++) {
            PcbPoint b0 = pb[j];
            PcbPoint b1 = pb[(j + 1) % nb];
            d = std::min(d, vt_geom_seg_seg_dist(a0, a1, b0, b1));
        }
    }
    return d;
}

void pad_corners(const PcbFootprint& fp, const PcbPad& pad, PcbPoint out[4]) {
    static const double kSx[4] = {-1.0, 1.0, 1.0, -1.0};
    static const double kSy[4] = {-1.0, -1.0, 1.0, 1.0};
    for (int i = 0; i < 4; i++) {
        PcbPoint loc(pad.dx_m + kSx[i] * 0.5 * pad.w_m,
                     pad.dy_m + kSy[i] * 0.5 * pad.h_m);
        PcbPoint r = vt_pcb_rotate(loc, fp.rot_deg);
        out[i] = PcbPoint(fp.x_m + r.x, fp.y_m + r.y);
    }
}

double pad_pad_dist(const PcbFootprint& fa, const PcbPad& pa,
                    const PcbFootprint& fb, const PcbPad& pb) {
    if (pa.round && pb.round) {
        PcbPoint ca = vt_pcb_pad_world(fa, pa);
        PcbPoint cb = vt_pcb_pad_world(fb, pb);
        double d = std::hypot(ca.x - cb.x, ca.y - cb.y) - 0.5 * pa.w_m -
                   0.5 * pb.w_m;
        return d > 0.0 ? d : 0.0;
    }
    if (pa.round || pb.round) {
        const PcbPad& rect_pad = pa.round ? pb : pa;
        const PcbFootprint& rect_fp = pa.round ? fb : fa;
        const PcbPad& circ_pad = pa.round ? pa : pb;
        const PcbFootprint& circ_fp = pa.round ? fa : fb;
        PcbPoint cc = vt_pcb_pad_world(circ_fp, circ_pad);
        double d = vt_pcb_pad_dist(rect_fp, rect_pad, cc) - 0.5 * circ_pad.w_m;
        return d > 0.0 ? d : 0.0;
    }
    PcbPoint ca[4];
    PcbPoint cb[4];
    pad_corners(fa, pa, ca);
    pad_corners(fb, pb, cb);
    return poly_poly_dist(ca, 4, cb, 4);
}

/* Distance from a segment to a pad, evaluated in the footprint frame. */
double pad_seg_dist(const PcbFootprint& fp, const PcbPad& pad, PcbPoint a,
                    PcbPoint b) {
    double ang = fp.rot_deg * kPi / 180.0;
    double c = std::cos(ang);
    double s = std::sin(ang);
    auto to_local = [&](PcbPoint p) {
        double rx = p.x - fp.x_m;
        double ry = p.y - fp.y_m;
        return PcbPoint(rx * c - ry * s, rx * s + ry * c);
    };
    PcbPoint la = to_local(a);
    PcbPoint lb = to_local(b);
    if (pad.round) {
        PcbPoint pc(pad.dx_m, pad.dy_m);
        double d = vt_geom_point_seg_dist(pc, la, lb) - 0.5 * pad.w_m;
        return d > 0.0 ? d : 0.0;
    }
    PcbRect r(pad.dx_m - 0.5 * pad.w_m, pad.dy_m - 0.5 * pad.h_m, pad.w_m,
              pad.h_m);
    if (vt_geom_clip_seg_rect(la, lb, r, nullptr, nullptr)) {
        return 0.0;
    }
    double d = vt_geom_point_rect_dist(la, r);
    d = std::min(d, vt_geom_point_rect_dist(lb, r));
    PcbPoint corners[4] = {PcbPoint(r.x, r.y), PcbPoint(r.x + r.w, r.y),
                           PcbPoint(r.x + r.w, r.y + r.h),
                           PcbPoint(r.x, r.y + r.h)};
    for (int i = 0; i < 4; i++) {
        d = std::min(d, vt_geom_point_seg_dist(corners[i], la, lb));
    }
    return d;
}

bool eff_xtalk_limit(const std::map<std::string, NetRule>& rules,
                     const std::string& net, double& limit) {
    auto it = rules.find(net);
    if (it == rules.end()) {
        return false;
    }
    if (it->second.has_xtalk) {
        limit = it->second.max_xtalk_db;
        return true;
    }
    if (it->second.high_speed) {
        limit = kDefaultHighSpeedXtalkDb;
        return true;
    }
    return false;
}

}  /* namespace */

SiOptions vt_si_default_options() {
    return SiOptions();
}

void vt_si_analyze(const PcbBoard& board, const ParseResult& parsed,
                   const Netlist& nl, const SiOptions& opts, SiReport& out) {
    out = SiReport();
    const double clear = opts.clearance_m > 0.0 ? opts.clearance_m
                                                : board.route_clearance_m;
    const double h = board.stackup.dielectric_m;
    const double er = board.stackup.er;
    const double default_w =
        opts.track_width_m > 0.0 ? opts.track_width_m : board.route_width_m;

    std::map<std::string, NetRule> rules;
    for (const NetConstraint& nc : parsed.circuit.net_constraints) {
        std::string net = resolve_net(nl, nc.net);
        NetRule& r = rules[net];
        for (const Attr& a : nc.attrs) {
            if (a.name == "z0_target" &&
                a.value.kind == AttrValue::Kind::Num && a.value.num > 0.0) {
                r.has_z0 = true;
                r.z0_target = a.value.num;
                r.line = nc.line;
            } else if (a.name == "max_crosstalk_db" &&
                       a.value.kind == AttrValue::Kind::Num) {
                r.has_xtalk = true;
                r.max_xtalk_db = a.value.num;
                r.line = nc.line;
            } else if (a.name == "high_speed") {
                if (a.value.kind == AttrValue::Kind::Bool) {
                    r.high_speed = a.value.flag;
                } else if (a.value.kind == AttrValue::Kind::Num) {
                    r.high_speed = a.value.num != 0.0;
                }
                r.line = nc.line;
            }
        }
    }

    std::map<std::string, SiNetSummary> summary;
    auto touch = [&](const std::string& net) -> SiNetSummary& {
        auto it = summary.find(net);
        if (it == summary.end()) {
            SiNetSummary s;
            s.net = net;
            it = summary.insert(std::make_pair(net, s)).first;
        }
        return it->second;
    };
    for (const PcbFootprint& fp : board.footprints) {
        for (const PcbPad& pad : fp.pads) {
            if (!pad.net.empty()) {
                touch(pad.net);
            }
        }
    }
    for (const PcbTrack& tr : board.tracks) {
        touch(tr.net);
    }
    for (const PcbVia& v : board.vias) {
        touch(v.net);
    }
    for (const PcbPlane& pl : board.planes) {
        touch(pl.net);
    }
    for (const auto& kv : rules) {
        touch(kv.first);
    }

    /* ---------------- geometric DRC: clearance ---------------- */
    auto add_clearance = [&](const std::string& net_a, const std::string& net_b,
                             PcbLayer layer, PcbPoint at, double gap) {
        SiViolation v;
        v.kind = SiViolationKind::Clearance;
        v.rule = "clearance";
        v.net = net_a;
        v.other_net = net_b;
        v.layer = pcb_layer_name(layer);
        v.x_m = at.x;
        v.y_m = at.y;
        v.measured = gap;
        v.limit = clear;
        v.message = "clearance " + fmt_mm(gap) + " below " + fmt_mm(clear) +
                    " between net " + net_a + " and net " + net_b + " on " +
                    v.layer;
        out.violations.push_back(v);
        out.clearance_count++;
    };

    for (size_t i = 0; i < board.tracks.size(); i++) {
        const PcbTrack& ti = board.tracks[i];
        if (ti.points.size() < 2) {
            continue;
        }
        for (size_t j = i + 1; j < board.tracks.size(); j++) {
            const PcbTrack& tj = board.tracks[j];
            if (tj.points.size() < 2 || ti.net == tj.net ||
                ti.layer != tj.layer) {
                continue;
            }
            double best = 1e30;
            PcbPoint at;
            bool found = false;
            for (size_t a = 0; a + 1 < ti.points.size(); a++) {
                for (size_t b = 0; b + 1 < tj.points.size(); b++) {
                    double d = vt_geom_seg_seg_dist(
                                   ti.points[a], ti.points[a + 1],
                                   tj.points[b], tj.points[b + 1]) -
                               0.5 * (ti.width_m + tj.width_m);
                    if (d < best) {
                        best = d;
                        at = PcbPoint(0.5 * (ti.points[a].x +
                                             ti.points[a + 1].x),
                                      0.5 * (ti.points[a].y +
                                             ti.points[a + 1].y));
                        found = true;
                    }
                }
            }
            if (found && best < clear - kEps) {
                add_clearance(ti.net, tj.net, ti.layer, at, best);
            }
        }
    }

    for (const PcbTrack& tr : board.tracks) {
        if (tr.points.size() < 2) {
            continue;
        }
        for (const PcbFootprint& fp : board.footprints) {
            if (!fp.has_place) {
                continue;
            }
            for (const PcbPad& pad : fp.pads) {
                if (pad.net == tr.net || pad.layer != tr.layer) {
                    continue;
                }
                double best = 1e30;
                for (size_t a = 0; a + 1 < tr.points.size(); a++) {
                    double d = pad_seg_dist(fp, pad, tr.points[a],
                                            tr.points[a + 1]) -
                               0.5 * tr.width_m;
                    if (d < best) {
                        best = d;
                    }
                }
                if (best < clear - kEps) {
                    add_clearance(tr.net, pad.net, tr.layer,
                                  vt_pcb_pad_world(fp, pad), best);
                }
            }
        }
        for (const PcbVia& v : board.vias) {
            if (v.net == tr.net) {
                continue;
            }
            double best = 1e30;
            for (size_t a = 0; a + 1 < tr.points.size(); a++) {
                double d = vt_geom_point_seg_dist(PcbPoint(v.x_m, v.y_m),
                                                  tr.points[a],
                                                  tr.points[a + 1]) -
                           0.5 * v.d_m - 0.5 * tr.width_m;
                if (d < best) {
                    best = d;
                }
            }
            if (best < clear - kEps) {
                add_clearance(tr.net, v.net, tr.layer,
                              PcbPoint(v.x_m, v.y_m), best);
            }
        }
    }

    for (size_t i = 0; i < board.footprints.size(); i++) {
        const PcbFootprint& fa = board.footprints[i];
        if (!fa.has_place) {
            continue;
        }
        for (size_t j = i; j < board.footprints.size(); j++) {
            const PcbFootprint& fb = board.footprints[j];
            if (!fb.has_place) {
                continue;
            }
            for (size_t pa = 0; pa < fa.pads.size(); pa++) {
                size_t pb_start = (i == j) ? pa + 1 : 0;
                for (size_t pb = pb_start; pb < fb.pads.size(); pb++) {
                    const PcbPad& p1 = fa.pads[pa];
                    const PcbPad& p2 = fb.pads[pb];
                    if (p1.net == p2.net || p1.layer != p2.layer) {
                        continue;
                    }
                    double d = pad_pad_dist(fa, p1, fb, p2);
                    if (d < clear - kEps) {
                        add_clearance(p1.net, p2.net, p1.layer,
                                      vt_pcb_pad_world(fa, p1), d);
                    }
                }
            }
        }
    }

    for (const PcbFootprint& fp : board.footprints) {
        if (!fp.has_place) {
            continue;
        }
        for (const PcbPad& pad : fp.pads) {
            for (const PcbVia& v : board.vias) {
                if (v.net == pad.net) {
                    continue;
                }
                double d = vt_pcb_pad_dist(fp, pad, PcbPoint(v.x_m, v.y_m)) -
                           0.5 * v.d_m;
                if (d < clear - kEps) {
                    add_clearance(v.net, pad.net, pad.layer,
                                  PcbPoint(v.x_m, v.y_m), d);
                }
            }
        }
    }

    for (size_t i = 0; i < board.vias.size(); i++) {
        for (size_t j = i + 1; j < board.vias.size(); j++) {
            const PcbVia& va = board.vias[i];
            const PcbVia& vb = board.vias[j];
            if (va.net == vb.net) {
                continue;
            }
            double d = std::hypot(va.x_m - vb.x_m, va.y_m - vb.y_m) -
                       0.5 * (va.d_m + vb.d_m);
            if (d < clear - kEps) {
                add_clearance(va.net, vb.net, PcbLayer::F_Cu,
                              PcbPoint(va.x_m, va.y_m), d);
            }
        }
    }

    /* ------------- ground-plane split return-path detection ------------- */
    for (const PcbPlane& pl : board.planes) {
        for (const PcbKeepout& k : board.keepouts) {
            if (k.layer != pl.layer) {
                continue;
            }
            for (const PcbTrack& tr : board.tracks) {
                if (tr.net == pl.net || tr.points.size() < 2) {
                    continue;
                }
                double hw = 0.5 * tr.width_m;
                PcbRect grow(k.rect.x - hw, k.rect.y - hw,
                             k.rect.w + 2.0 * hw, k.rect.h + 2.0 * hw);
                bool hit = false;
                PcbPoint at;
                for (size_t a = 0; a + 1 < tr.points.size() && !hit; a++) {
                    PcbPoint en;
                    PcbPoint lv;
                    if (vt_geom_clip_seg_rect(tr.points[a], tr.points[a + 1],
                                              grow, &en, &lv)) {
                        at = PcbPoint(0.5 * (en.x + lv.x), 0.5 * (en.y + lv.y));
                        hit = true;
                    }
                }
                if (!hit) {
                    continue;
                }
                SiViolation v;
                v.kind = SiViolationKind::PlaneSplit;
                v.rule = "plane_split";
                v.net = tr.net;
                v.other_net = pl.net;
                v.layer = pcb_layer_name(tr.layer);
                v.detail = k.name;
                v.x_m = at.x;
                v.y_m = at.y;
                v.measured = 0.0;
                v.limit = 0.0;
                v.message = "net " + tr.net + " " + v.layer +
                            " trace crosses the " + pcb_layer_name(pl.layer) +
                            " " + pl.net + " plane slot " + k.name +
                            " (return path interrupted)";
                out.violations.push_back(v);
                out.plane_split_count++;
                touch(tr.net);
                summary[tr.net].split_crossings++;
            }
        }
    }

    /* --------------- parallel-run crosstalk scan --------------- */
    const double range_m =
        opts.coupling_range_m > 0.0 ? opts.coupling_range_m : 2.0 * h;
    const double rise =
        opts.rise_time_s > 0.0 ? opts.rise_time_s : 1e-9;
    std::map<std::pair<std::string, std::string>, PairWorst> pairs;

    for (size_t i = 0; i < board.tracks.size(); i++) {
        const PcbTrack& ta = board.tracks[i];
        if (ta.points.size() < 2) {
            continue;
        }
        for (size_t j = i + 1; j < board.tracks.size(); j++) {
            const PcbTrack& tb = board.tracks[j];
            if (tb.points.size() < 2 || ta.net == tb.net ||
                ta.layer != tb.layer) {
                continue;
            }
            std::string na = ta.net < tb.net ? ta.net : tb.net;
            std::string nb = ta.net < tb.net ? tb.net : ta.net;
            for (size_t a = 0; a + 1 < ta.points.size(); a++) {
                double ax = ta.points[a + 1].x - ta.points[a].x;
                double ay = ta.points[a + 1].y - ta.points[a].y;
                double la = std::hypot(ax, ay);
                if (la < 1e-12) {
                    continue;
                }
                double ux = ax / la;
                double uy = ay / la;
                for (size_t b = 0; b + 1 < tb.points.size(); b++) {
                    double bx = tb.points[b + 1].x - tb.points[b].x;
                    double by = tb.points[b + 1].y - tb.points[b].y;
                    double lb = std::hypot(bx, by);
                    if (lb < 1e-12) {
                        continue;
                    }
                    double cx = std::fabs(ux * (by / lb) - uy * (bx / lb));
                    if (cx > 0.173648) {
                        continue;   /* not parallel within 10 degrees */
                    }
                    double d0 = std::fabs(ux * (tb.points[b].y -
                                                ta.points[a].y) -
                                          uy * (tb.points[b].x -
                                                ta.points[a].x));
                    double d1 = std::fabs(ux * (tb.points[b + 1].y -
                                                ta.points[a].y) -
                                          uy * (tb.points[b + 1].x -
                                                ta.points[a].x));
                    double spacing = 0.5 * (d0 + d1);
                    double gap = spacing - 0.5 * (ta.width_m + tb.width_m);
                    if (gap <= 1e-6 || gap > range_m) {
                        continue;
                    }
                    double s0 = (tb.points[b].x - ta.points[a].x) * ux +
                                (tb.points[b].y - ta.points[a].y) * uy;
                    double s1 = (tb.points[b + 1].x - ta.points[a].x) * ux +
                                (tb.points[b + 1].y - ta.points[a].y) * uy;
                    if (s0 > s1) {
                        std::swap(s0, s1);
                    }
                    double lo = std::max(0.0, s0);
                    double hi = std::min(la, s1);
                    if (hi - lo <= 1e-6) {
                        continue;
                    }
                    double db = vt_si_crosstalk_next_db(
                        0.5 * (ta.width_m + tb.width_m), gap, h, er,
                        hi - lo, rise);
                    double tm = 0.5 * (lo + hi);
                    PcbPoint at(ta.points[a].x + ux * tm,
                                ta.points[a].y + uy * tm);
                    std::pair<std::string, std::string> key(na, nb);
                    auto it = pairs.find(key);
                    if (it == pairs.end() || db > it->second.db) {
                        PairWorst pw;
                        pw.db = db;
                        pw.gap = gap;
                        pw.length = hi - lo;
                        pw.x = at.x;
                        pw.y = at.y;
                        pw.layer = ta.layer;
                        pairs[key] = pw;
                    }
                }
            }
        }
    }

    for (const auto& kv : pairs) {
        const std::string& na = kv.first.first;
        const std::string& nb = kv.first.second;
        const PairWorst& pw = kv.second;
        SiNetSummary& sa = touch(na);
        SiNetSummary& sb = touch(nb);
        if (pw.db > sa.worst_crosstalk_db) {
            sa.worst_crosstalk_db = pw.db;
        }
        if (pw.db > sb.worst_crosstalk_db) {
            sb.worst_crosstalk_db = pw.db;
        }
        double limit_a = 0.0;
        double limit_b = 0.0;
        bool has_a = eff_xtalk_limit(rules, na, limit_a);
        bool has_b = eff_xtalk_limit(rules, nb, limit_b);
        if (!has_a && !has_b) {
            continue;
        }
        std::string net;
        std::string other;
        double limit = 0.0;
        if (has_a && has_b) {
            if (limit_a <= limit_b) {
                net = na;
                other = nb;
                limit = limit_a;
            } else {
                net = nb;
                other = na;
                limit = limit_b;
            }
        } else if (has_a) {
            net = na;
            other = nb;
            limit = limit_a;
        } else {
            net = nb;
            other = na;
            limit = limit_b;
        }
        if (pw.db <= limit) {
            continue;
        }
        SiViolation v;
        v.kind = SiViolationKind::Crosstalk;
        v.rule = "crosstalk";
        v.net = net;
        v.other_net = other;
        v.layer = pcb_layer_name(pw.layer);
        v.x_m = pw.x;
        v.y_m = pw.y;
        v.measured = pw.db;
        v.limit = limit;
        v.message = "parallel run of " + na + " and " + nb + " on " + v.layer +
                    " couples " + fmt_num(pw.db, 4) + " dB over " +
                    fmt_mm(pw.length) + " at " + fmt_mm(pw.gap) +
                    " gap, above the " + fmt_num(limit, 4) + " dB limit";
        out.violations.push_back(v);
        out.crosstalk_count++;
    }

    /* ------------- microstrip Z0 validation ------------- */
    for (const auto& kv : rules) {
        const NetRule& r = kv.second;
        if (!r.has_z0) {
            continue;
        }
        double width = default_w;
        for (const PcbTrack& tr : board.tracks) {
            if (tr.net == kv.first) {
                width = tr.width_m;
                break;
            }
        }
        double z0 = vt_si_z0(width, h, er);
        SiNetSummary& s = touch(kv.first);
        s.has_z0 = true;
        s.z0_ohm = z0;
        s.z0_target_ohm = r.z0_target;
        if (z0 <= 0.0) {
            continue;
        }
        double dev = std::fabs(z0 - r.z0_target) / r.z0_target;
        if (dev <= opts.z0_tol_fraction) {
            continue;
        }
        SiViolation v;
        v.kind = SiViolationKind::Impedance;
        v.rule = "z0";
        v.net = kv.first;
        v.layer = "F.Cu";
        v.x_m = 0.0;
        v.y_m = 0.0;
        v.measured = z0;
        v.limit = r.z0_target;
        v.detail = "z0_target";
        v.message = "net " + kv.first + " microstrip Z0 " + fmt_num(z0, 4) +
                    " ohm deviates from target " + fmt_num(r.z0_target, 4) +
                    " ohm by " + fmt_num(dev * 100.0, 3) + "% (" +
                    fmt_mm(width) + " wide over " + fmt_mm(h) + " dielectric)";
        out.violations.push_back(v);
        out.z0_count++;
    }

    for (const auto& kv : summary) {
        out.nets.push_back(kv.second);
    }
}

}  /* namespace vtrace */
