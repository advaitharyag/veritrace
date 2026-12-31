#include "router.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <queue>
#include <set>

namespace vtrace {

namespace {

const double kFree = 1e30;
const double kSqrt2 = 1.4142135623730951;

struct PadRef {
    const PcbFootprint* fp;
    const PcbPad* pad;
    PcbPoint centre;
};

struct GoalNode {
    int layer;              /* 0 = F.Cu, 1 = B.Cu */
    int cxy;                /* iy * nx + ix */
    PcbPoint p;
};

struct Obstacle {
    enum Kind { PadK, SegK, CircK, RectK };
    Kind kind;
    const PcbFootprint* fp;
    const PcbPad* pad;
    PcbPoint a;
    PcbPoint b;
    double r;               /* copper radius for segments and vias */
    PcbRect rect;
    double minx, miny, maxx, maxy;
};

struct PathNode {
    PcbPoint p;
    int layer;
};

int layer_index(PcbLayer l) { return l == PcbLayer::B_Cu ? 1 : 0; }
PcbLayer layer_of(int idx) { return idx == 1 ? PcbLayer::B_Cu : PcbLayer::F_Cu; }

struct RouteCtx {
    PcbBoard* board;
    double g;
    double width;
    double clearance;
    double half_w;
    double via_d;
    double via_drill;
    double via_cost;
    int max_exp;

    std::string net;
    int nx;
    int ny;
    bool allowed[2];
    std::vector<Obstacle> obstacles[2];
    std::vector<unsigned char> blocked[2];
    std::vector<unsigned char> via_blocked;

    std::vector<GoalNode> goals;
    std::vector<int> goal_idx_of;
    std::vector<unsigned char> is_goal;

    std::vector<double> gscore;
    std::vector<int> came;
    std::vector<int> seen;
    int stamp;
    std::string fail_reason;

    RouteCtx()
        : board(nullptr), g(0.25e-3), width(0.25e-3), clearance(0.2e-3),
          half_w(0.125e-3), via_d(0.6e-3), via_drill(0.3e-3), via_cost(16.0),
          max_exp(300000), nx(0), ny(0), stamp(0) {
        allowed[0] = true;
        allowed[1] = true;
    }
};

bool edge_blocked(const RouteCtx& c, PcbPoint p, double gap) {
    return p.x < gap || p.y < gap || p.x > c.board->w_m - gap ||
           p.y > c.board->h_m - gap;
}

bool point_blocked(const std::vector<Obstacle>& obs, PcbPoint p, double gap) {
    for (const Obstacle& o : obs) {
        if (p.x < o.minx || p.x > o.maxx || p.y < o.miny || p.y > o.maxy) {
            continue;
        }
        switch (o.kind) {
            case Obstacle::PadK:
                if (vt_pcb_pad_dist(*o.fp, *o.pad, p) < gap) {
                    return true;
                }
                break;
            case Obstacle::SegK:
                if (vt_geom_point_seg_dist(p, o.a, o.b) < gap + o.r) {
                    return true;
                }
                break;
            case Obstacle::CircK:
                if (std::hypot(p.x - o.a.x, p.y - o.a.y) < gap + o.r) {
                    return true;
                }
                break;
            case Obstacle::RectK:
                if (vt_geom_point_rect_dist(p, o.rect) < gap) {
                    return true;
                }
                break;
        }
    }
    return false;
}

void build_obstacles(RouteCtx& c, const std::string& net) {
    c.net = net;
    c.obstacles[0].clear();
    c.obstacles[1].clear();
    double max_gap = std::max(c.clearance + c.half_w,
                              c.clearance + 0.5 * c.via_d);
    for (const PcbFootprint& fp : c.board->footprints) {
        if (!fp.has_place) {
            continue;
        }
        for (const PcbPad& pad : fp.pads) {
            if (pad.net == net) {
                continue;
            }
            Obstacle o;
            o.kind = Obstacle::PadK;
            o.fp = &fp;
            o.pad = &pad;
            o.r = 0.0;
            PcbPoint ctr = vt_pcb_pad_world(fp, pad);
            double r = 0.5 * std::hypot(pad.w_m, pad.h_m) + max_gap;
            o.minx = ctr.x - r;
            o.maxx = ctr.x + r;
            o.miny = ctr.y - r;
            o.maxy = ctr.y + r;
            c.obstacles[layer_index(pad.layer)].push_back(o);
        }
    }
    for (const PcbTrack& tr : c.board->tracks) {
        if (tr.net == net || tr.points.size() < 2) {
            continue;
        }
        if (tr.layer != PcbLayer::F_Cu && tr.layer != PcbLayer::B_Cu) {
            continue;
        }
        int li = layer_index(tr.layer);
        double rad = 0.5 * tr.width_m;
        double bb = rad + max_gap;
        for (size_t i = 0; i + 1 < tr.points.size(); i++) {
            Obstacle o;
            o.kind = Obstacle::SegK;
            o.fp = nullptr;
            o.pad = nullptr;
            o.a = tr.points[i];
            o.b = tr.points[i + 1];
            o.r = rad;
            o.minx = std::min(o.a.x, o.b.x) - bb;
            o.maxx = std::max(o.a.x, o.b.x) + bb;
            o.miny = std::min(o.a.y, o.b.y) - bb;
            o.maxy = std::max(o.a.y, o.b.y) + bb;
            c.obstacles[li].push_back(o);
        }
    }
    for (const PcbVia& v : c.board->vias) {
        if (v.net == net) {
            continue;
        }
        double rad = 0.5 * v.d_m;
        double bb = rad + max_gap;
        for (int li = 0; li < 2; li++) {
            Obstacle o;
            o.kind = Obstacle::CircK;
            o.fp = nullptr;
            o.pad = nullptr;
            o.a = PcbPoint(v.x_m, v.y_m);
            o.b = o.a;
            o.r = rad;
            o.minx = v.x_m - bb;
            o.maxx = v.x_m + bb;
            o.miny = v.y_m - bb;
            o.maxy = v.y_m + bb;
            c.obstacles[li].push_back(o);
        }
    }
    for (const PcbKeepout& k : c.board->keepouts) {
        if (k.layer != PcbLayer::F_Cu && k.layer != PcbLayer::B_Cu) {
            continue;
        }
        Obstacle o;
        o.kind = Obstacle::RectK;
        o.fp = nullptr;
        o.pad = nullptr;
        o.r = 0.0;
        o.rect = k.rect;
        o.minx = k.rect.x - max_gap;
        o.maxx = k.rect.x + k.rect.w + max_gap;
        o.miny = k.rect.y - max_gap;
        o.maxy = k.rect.y + k.rect.h + max_gap;
        c.obstacles[layer_index(k.layer)].push_back(o);
    }
}

void build_blocked(RouteCtx& c) {
    int nxy = c.nx * c.ny;
    double gap_track = c.clearance + c.half_w;
    double gap_via = c.clearance + 0.5 * c.via_d;
    for (int li = 0; li < 2; li++) {
        c.blocked[li].assign(nxy, 0);
        if (!c.allowed[li]) {
            std::fill(c.blocked[li].begin(), c.blocked[li].end(), 1);
            continue;
        }
        for (int iy = 0; iy < c.ny; iy++) {
            for (int ix = 0; ix < c.nx; ix++) {
                PcbPoint p(ix * c.g, iy * c.g);
                if (edge_blocked(c, p, gap_track) ||
                    point_blocked(c.obstacles[li], p, gap_track)) {
                    c.blocked[li][iy * c.nx + ix] = 1;
                }
            }
        }
    }
    c.via_blocked.assign(nxy, 0);
    if (!c.allowed[0] || !c.allowed[1]) {
        std::fill(c.via_blocked.begin(), c.via_blocked.end(), 1);
        return;
    }
    for (int iy = 0; iy < c.ny; iy++) {
        for (int ix = 0; ix < c.nx; ix++) {
            PcbPoint p(ix * c.g, iy * c.g);
            if (edge_blocked(c, p, gap_via) ||
                point_blocked(c.obstacles[0], p, gap_via) ||
                point_blocked(c.obstacles[1], p, gap_via)) {
                c.via_blocked[iy * c.nx + ix] = 1;
            }
        }
    }
}

void reset_goals(RouteCtx& c) {
    int total = 2 * c.nx * c.ny;
    c.goals.clear();
    c.goal_idx_of.assign(total, -1);
    c.is_goal.assign(total, 0);
}

void add_goal(RouteCtx& c, int layer, PcbPoint p,
              std::vector<PcbPoint>& tree) {
    int ix = (int)std::llround(p.x / c.g);
    int iy = (int)std::llround(p.y / c.g);
    if (ix < 0) {
        ix = 0;
    }
    if (ix > c.nx - 1) {
        ix = c.nx - 1;
    }
    if (iy < 0) {
        iy = 0;
    }
    if (iy > c.ny - 1) {
        iy = c.ny - 1;
    }
    int cxy = iy * c.nx + ix;
    int idx = layer * c.nx * c.ny + cxy;
    if (!c.is_goal[idx]) {
        GoalNode g;
        g.layer = layer;
        g.cxy = cxy;
        g.p = p;
        c.goals.push_back(g);
        c.goal_idx_of[idx] = (int)c.goals.size() - 1;
        c.is_goal[idx] = 1;
    }
    tree.push_back(p);
}

bool astar(RouteCtx& c, PcbPoint src, std::vector<PathNode>& path) {
    path.clear();
    c.fail_reason.clear();
    if (c.goals.empty()) {
        c.fail_reason = "no routing targets";
        return false;
    }
    int nxy = c.nx * c.ny;
    int total = 2 * nxy;
    if ((int)c.gscore.size() != total) {
        c.gscore.assign(total, kFree);
        c.came.assign(total, -1);
        c.seen.assign(total, 0);
        c.stamp = 0;
    }
    c.stamp++;
    int six = (int)std::llround(src.x / c.g);
    int siy = (int)std::llround(src.y / c.g);
    if (six < 0) {
        six = 0;
    }
    if (six > c.nx - 1) {
        six = c.nx - 1;
    }
    if (siy < 0) {
        siy = 0;
    }
    if (siy > c.ny - 1) {
        siy = c.ny - 1;
    }
    int start = siy * c.nx + six;

    struct Item {
        double f;
        double g;
        int idx;
    };
    struct Cmp {
        bool operator()(const Item& a, const Item& b) const {
            if (a.f != b.f) {
                return a.f > b.f;
            }
            return a.idx > b.idx;
        }
    };
    std::priority_queue<Item, std::vector<Item>, Cmp> pq;

    auto heuristic = [&](int layer, int cxy) -> double {
        int ix = cxy % c.nx;
        int iy = cxy / c.nx;
        double best = kFree;
        for (const GoalNode& gn : c.goals) {
            int gx = gn.cxy % c.nx;
            int gy = gn.cxy / c.nx;
            double dx = std::fabs((double)(ix - gx));
            double dy = std::fabs((double)(iy - gy));
            double oct =
                (dx > dy) ? dx + (kSqrt2 - 1.0) * dy : dy + (kSqrt2 - 1.0) * dx;
            double h = oct * c.g;
            if (gn.layer != layer) {
                h += c.via_cost * c.g;
            }
            if (h < best) {
                best = h;
            }
        }
        return best;
    };

    c.seen[start] = c.stamp;
    c.gscore[start] = 0.0;
    c.came[start] = -1;
    pq.push(Item{heuristic(0, start), 0.0, start});

    static const int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};

    int expansions = 0;
    int goal_idx = -1;
    while (!pq.empty()) {
        Item cur = pq.top();
        pq.pop();
        if (c.seen[cur.idx] != c.stamp ||
            cur.g > c.gscore[cur.idx] + 1e-18) {
            continue;
        }
        if (c.is_goal[cur.idx]) {
            goal_idx = cur.idx;
            break;
        }
        if (++expansions > c.max_exp) {
            c.fail_reason = "search limit reached";
            return false;
        }
        int layer = cur.idx / nxy;
        int cxy = cur.idx - layer * nxy;
        int ix = cxy % c.nx;
        int iy = cxy / c.nx;
        const std::vector<unsigned char>& blk = c.blocked[layer];
        for (int k = 0; k < 8; k++) {
            int nix = ix + kDx[k];
            int niy = iy + kDy[k];
            if (nix < 0 || niy < 0 || nix >= c.nx || niy >= c.ny) {
                continue;
            }
            int ncxy = niy * c.nx + nix;
            int nidx = layer * nxy + ncxy;
            if (!c.is_goal[nidx]) {
                if (blk[ncxy]) {
                    continue;
                }
                if (kDx[k] != 0 && kDy[k] != 0 &&
                    (blk[iy * c.nx + nix] || blk[niy * c.nx + ix])) {
                    continue;
                }
            }
            double step =
                (kDx[k] != 0 && kDy[k] != 0) ? kSqrt2 * c.g : c.g;
            double ng = cur.g + step;
            if (c.seen[nidx] != c.stamp || ng < c.gscore[nidx] - 1e-18) {
                c.seen[nidx] = c.stamp;
                c.gscore[nidx] = ng;
                c.came[nidx] = cur.idx;
                pq.push(Item{ng + heuristic(layer, ncxy), ng, nidx});
            }
        }
        int other = 1 - layer;
        if (c.allowed[other] && !c.via_blocked[cxy]) {
            int nidx = other * nxy + cxy;
            double ng = cur.g + c.via_cost * c.g;
            if (c.seen[nidx] != c.stamp || ng < c.gscore[nidx] - 1e-18) {
                c.seen[nidx] = c.stamp;
                c.gscore[nidx] = ng;
                c.came[nidx] = cur.idx;
                pq.push(Item{ng + heuristic(other, cxy), ng, nidx});
            }
        }
    }
    if (goal_idx < 0) {
        if (c.fail_reason.empty()) {
            c.fail_reason = "no path";
        }
        return false;
    }

    std::vector<int> rev;
    for (int idx = goal_idx; idx >= 0; idx = c.came[idx]) {
        rev.push_back(idx);
        if (idx == start) {
            break;
        }
    }
    if (rev.empty() || rev.back() != start) {
        c.fail_reason = "path reconstruction failed";
        return false;
    }
    path.reserve(rev.size() + 1);
    path.push_back(PathNode{src, 0});
    for (size_t k = rev.size(); k-- > 0;) {
        int idx = rev[k];
        int layer = idx / nxy;
        int cxy = idx - layer * nxy;
        PcbPoint p((cxy % c.nx) * c.g, (cxy / c.nx) * c.g);
        if (idx == goal_idx) {
            int gi = c.goal_idx_of[idx];
            if (gi >= 0) {
                p = c.goals[gi].p;
            }
        }
        if (path.back().layer == layer &&
            std::fabs(path.back().p.x - p.x) < 1e-12 &&
            std::fabs(path.back().p.y - p.y) < 1e-12) {
            continue;
        }
        path.push_back(PathNode{p, layer});
    }
    return true;
}

void simplify_polyline(std::vector<PcbPoint>& pts) {
    if (pts.size() < 3) {
        return;
    }
    std::vector<PcbPoint> out;
    out.push_back(pts[0]);
    for (size_t i = 1; i + 1 < pts.size(); i++) {
        PcbPoint a = out.back();
        PcbPoint b = pts[i];
        PcbPoint d = pts[i + 1];
        double cross = (b.x - a.x) * (d.y - b.y) - (b.y - a.y) * (d.x - b.x);
        double len1 = std::hypot(b.x - a.x, b.y - a.y);
        double len2 = std::hypot(d.x - b.x, d.y - b.y);
        if (std::fabs(cross) > 1e-9 * len1 * len2) {
            out.push_back(b);
        }
    }
    out.push_back(pts.back());
    pts.swap(out);
}

void emit_path(RouteCtx& c, const std::vector<PathNode>& path,
               RouteNetResult& nr) {
    size_t i = 0;
    while (i + 1 < path.size()) {
        int layer = path[i].layer;
        size_t j = i;
        while (j + 1 < path.size() && path[j + 1].layer == layer) {
            j++;
        }
        if (j > i) {
            std::vector<PcbPoint> pts;
            for (size_t k = i; k <= j; k++) {
                if (pts.empty() ||
                    std::fabs(pts.back().x - path[k].p.x) > 1e-12 ||
                    std::fabs(pts.back().y - path[k].p.y) > 1e-12) {
                    pts.push_back(path[k].p);
                }
            }
            simplify_polyline(pts);
            if (pts.size() >= 2) {
                PcbTrack tr;
                tr.net = c.net;
                tr.layer = layer_of(layer);
                tr.width_m = c.width;
                tr.points = pts;
                tr.manual = false;
                for (size_t k = 0; k + 1 < pts.size(); k++) {
                    nr.length_m += std::hypot(pts[k + 1].x - pts[k].x,
                                              pts[k + 1].y - pts[k].y);
                }
                c.board->tracks.push_back(tr);
                nr.segments++;
            }
        }
        if (j + 1 < path.size()) {
            PcbVia v;
            v.net = c.net;
            v.x_m = path[j].p.x;
            v.y_m = path[j].p.y;
            v.d_m = c.via_d;
            v.drill_m = c.via_drill;
            v.manual = false;
            c.board->vias.push_back(v);
            nr.vias++;
        }
        i = j + 1;
    }
}

bool route_one(RouteCtx& c, const std::string& net,
               const std::vector<PadRef>& pads, bool has_plane,
               RouteNetResult& nr) {
    nr = RouteNetResult();
    nr.net = net;
    if (pads.empty()) {
        nr.ok = true;
        return true;
    }
    if (has_plane) {
        for (const PadRef& pr : pads) {
            PcbVia v;
            v.net = net;
            v.x_m = pr.centre.x;
            v.y_m = pr.centre.y;
            v.d_m = c.via_d;
            v.drill_m = c.via_drill;
            v.manual = false;
            c.board->vias.push_back(v);
            nr.vias++;
        }
        nr.connections = (int)pads.size();
        nr.ok = true;
        return true;
    }
    if (pads.size() < 2) {
        nr.ok = true;
        return true;
    }
    for (int li = 0; li < 2; li++) {
        c.allowed[li] = true;
        PcbLayer L = layer_of(li);
        for (const PcbPlane& pl : c.board->planes) {
            if (pl.layer == L && pl.net != net) {
                c.allowed[li] = false;
            }
        }
    }
    build_obstacles(c, net);
    build_blocked(c);
    reset_goals(c);

    std::vector<PcbPoint> tree;
    for (const PcbTrack& tr : c.board->tracks) {
        if (!tr.manual || tr.net != net) {
            continue;
        }
        if (tr.layer != PcbLayer::F_Cu && tr.layer != PcbLayer::B_Cu) {
            continue;
        }
        for (const PcbPoint& p : tr.points) {
            add_goal(c, layer_index(tr.layer), p, tree);
        }
    }
    for (const PcbVia& v : c.board->vias) {
        if (!v.manual || v.net != net) {
            continue;
        }
        add_goal(c, 0, PcbPoint(v.x_m, v.y_m), tree);
        add_goal(c, 1, PcbPoint(v.x_m, v.y_m), tree);
    }

    std::vector<size_t> remaining;
    for (size_t i = 1; i < pads.size(); i++) {
        remaining.push_back(i);
    }
    add_goal(c, 0, pads[0].centre, tree);

    bool ok = true;
    std::string fail_msg;
    while (!remaining.empty()) {
        size_t best_i = 0;
        double best_d = kFree;
        for (size_t k = 0; k < remaining.size(); k++) {
            PcbPoint pc = pads[remaining[k]].centre;
            double dmin = kFree;
            for (const PcbPoint& tp : tree) {
                double d = std::hypot(pc.x - tp.x, pc.y - tp.y);
                if (d < dmin) {
                    dmin = d;
                }
            }
            if (dmin < best_d) {
                best_d = dmin;
                best_i = k;
            }
        }
        size_t pad_i = remaining[best_i];
        std::vector<PathNode> path;
        if (!astar(c, pads[pad_i].centre, path)) {
            ok = false;
            fail_msg = "cannot connect " + pads[pad_i].fp->ref + "." +
                       pads[pad_i].pad->pin + ": " + c.fail_reason;
            break;
        }
        emit_path(c, path, nr);
        nr.connections++;
        for (const PathNode& n : path) {
            add_goal(c, n.layer, n.p, tree);
        }
        remaining.erase(remaining.begin() + best_i);
    }
    nr.ok = ok;
    if (!ok) {
        nr.message = fail_msg;
    }
    return ok;
}

bool route_net_set(RouteCtx& c, const std::set<std::string>& net_set,
                   RouteResult& out) {
    bool all_ok = true;
    for (const std::string& net : net_set) {
        std::vector<PadRef> pads;
        for (const PcbFootprint& fp : c.board->footprints) {
            if (!fp.has_place) {
                continue;
            }
            for (const PcbPad& pad : fp.pads) {
                if (pad.net != net) {
                    continue;
                }
                PadRef pr;
                pr.fp = &fp;
                pr.pad = &pad;
                pr.centre = vt_pcb_pad_world(fp, pad);
                pads.push_back(pr);
            }
        }
        bool has_plane = false;
        for (const PcbPlane& pl : c.board->planes) {
            if (pl.net == net) {
                has_plane = true;
            }
        }
        bool routable = pads.size() >= 2 || (has_plane && !pads.empty());
        if (!routable) {
            continue;
        }
        RouteNetResult nr;
        bool ok = route_one(c, net, pads, has_plane, nr);
        out.nets_total++;
        out.segments += nr.segments;
        out.vias += nr.vias;
        out.length_m += nr.length_m;
        if (ok) {
            out.nets_routed++;
        } else {
            out.nets_failed++;
            all_ok = false;
        }
        out.nets.push_back(nr);
    }
    out.ok = all_ok;
    return all_ok;
}

bool init_ctx(RouteCtx& c, PcbBoard& board, const RouteOptions& opts) {
    c.board = &board;
    c.g = opts.grid_m > 0.0 ? opts.grid_m : 0.25e-3;
    c.width = opts.width_m > 0.0 ? opts.width_m : board.route_width_m;
    c.clearance = opts.clearance_m > 0.0 ? opts.clearance_m
                                         : board.route_clearance_m;
    c.half_w = 0.5 * c.width;
    c.via_d = opts.via_d_m;
    c.via_drill = opts.via_drill_m;
    c.via_cost = opts.via_cost;
    c.max_exp = opts.max_expansions;
    c.nx = (int)std::floor(board.w_m / c.g) + 1;
    c.ny = (int)std::floor(board.h_m / c.g) + 1;
    return c.nx >= 2 && c.ny >= 2;
}

}  /* namespace */

bool vt_router_route(PcbBoard& board, const RouteOptions& opts,
                     RouteResult& out) {
    out = RouteResult();
    board.tracks.erase(std::remove_if(board.tracks.begin(), board.tracks.end(),
                                      [](const PcbTrack& t) {
                                          return !t.manual;
                                      }),
                       board.tracks.end());
    board.vias.erase(std::remove_if(board.vias.begin(), board.vias.end(),
                                    [](const PcbVia& v) { return !v.manual; }),
                     board.vias.end());

    RouteCtx c;
    if (!init_ctx(c, board, opts)) {
        out.ok = false;
        return false;
    }
    std::set<std::string> net_set;
    for (const PcbFootprint& fp : board.footprints) {
        if (!fp.has_place) {
            continue;
        }
        for (const PcbPad& pad : fp.pads) {
            if (!pad.net.empty()) {
                net_set.insert(pad.net);
            }
        }
    }
    for (const PcbPlane& pl : board.planes) {
        net_set.insert(pl.net);
    }
    return route_net_set(c, net_set, out);
}

bool vt_router_reroute(PcbBoard& board, const std::string& moved_ref,
                       const RouteOptions& opts, RouteResult& out) {
    out = RouteResult();
    const PcbFootprint* fp = vt_pcb_find_footprint(board, moved_ref);
    if (fp == nullptr) {
        out.ok = false;
        return false;
    }
    std::set<std::string> affected;
    for (const PcbPad& pad : fp->pads) {
        if (!pad.net.empty()) {
            affected.insert(pad.net);
        }
    }
    board.tracks.erase(
        std::remove_if(board.tracks.begin(), board.tracks.end(),
                       [&](const PcbTrack& t) {
                           return !t.manual && affected.count(t.net) > 0;
                       }),
        board.tracks.end());
    board.vias.erase(
        std::remove_if(board.vias.begin(), board.vias.end(),
                       [&](const PcbVia& v) {
                           return !v.manual && affected.count(v.net) > 0;
                       }),
        board.vias.end());
    if (affected.empty()) {
        out.ok = true;
        return true;
    }
    RouteCtx c;
    if (!init_ctx(c, board, opts)) {
        out.ok = false;
        return false;
    }
    return route_net_set(c, affected, out);
}

}  /* namespace vtrace */
