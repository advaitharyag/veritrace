#include "mna.h"
#include "matrix.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Gmin = 1e-12 S prevents singular matrix on floating nodes */
#define VT_MNA_GMIN 1e-12
/* Newton stops once the max KCL/constraint residual drops below this. */
#define VT_MNA_RES_TOL 1e-9
#define VT_MNA_MAX_ITER 200
/* Damping: no single Newton iteration may move a node further than 1 V,
   which keeps the exponential device models from overshooting. */
#define VT_MNA_STEP_LIMIT 1.0
/* Caps the exp() argument of the diode law; the conductance stamp
   self-limits the Newton step once the clamp is active. */
#define VT_MNA_EXPO_CLAMP 60.0
#define VT_MNA_TRAN_MAX_ITER 100

#define VT_TWO_PI 6.28318530717958647692

struct vt_mna {
    char **names;
    int node_cap;
    int node_count;
    vt_mna_elem *elems;
    int elem_cap;
    int elem_count;
    double *v_dc;
    double *hist_c_v;
    double *hist_c_i;
    double *hist_l_v;
    double *hist_l_i;
    vt_mna_step_fn step_fn;
    void *step_user;
};

static double node_v(const double *x, int node) {
    return node > 0 ? x[node - 1] : 0.0;
}

static double clamp_expo(double e) {
    return e > VT_MNA_EXPO_CLAMP ? VT_MNA_EXPO_CLAMP : e;
}

/* Terminal diode current and its incremental conductance di/dv.
   With rs > 0 the implicit law i = isat*(exp((v - i*rs)/nvt) - 1) is
   solved for i by an inner Newton loop at the current terminal v. */
static double diode_i_g(double v, const vt_mna_elem *e, double *g_out) {
    double nvt = e->n_exp * VT_MNA_VT;
    double ex, gd;

    if (e->rs <= 0.0) {
        ex = clamp_expo(v / nvt);
        gd = e->isat / nvt * exp(ex);
        *g_out = gd;
        return e->isat * (exp(ex) - 1.0);
    }
    {
        double i = 0.0;
        int k;
        for (k = 0; k < 30; k++) {
            double id, f, df, step;
            ex = clamp_expo((v - i * e->rs) / nvt);
            gd = e->isat / nvt * exp(ex);
            id = e->isat * (exp(ex) - 1.0);
            f = id - i;
            df = -gd * e->rs - 1.0;
            step = f / df;
            i -= step;
            if (fabs(step) < 1e-15) {
                break;
            }
        }
        ex = clamp_expo((v - i * e->rs) / nvt);
        gd = e->isat / nvt * exp(ex);
        *g_out = gd / (1.0 + e->rs * gd);
        return i;
    }
}

/* Level-1 NMOS: returns drain current, gds and gm at (vgs, vds). */
static void nmos_model(const vt_mna_elem *e, double vgs, double vds,
                       double *i_out, double *gds_out, double *gm_out) {
    double vov = vgs - e->vth;
    double i = 0.0, gds = 0.0, gm = 0.0;

    if (vov > 0.0) {
        if (vds < vov) {
            double base = e->kn * (vov * vds - 0.5 * vds * vds);
            i = base * (1.0 + e->lambda * vds);
            gds = e->kn * ((vov - vds) * (1.0 + e->lambda * vds) - base * e->lambda);
            gm = e->kn * vds * (1.0 + e->lambda * vds);
        } else {
            i = 0.5 * e->kn * vov * vov * (1.0 + e->lambda * vds);
            gds = 0.5 * e->kn * vov * vov * e->lambda;
            gm = e->kn * vov * (1.0 + e->lambda * vds);
        }
    }
    *i_out = i;
    *gds_out = gds;
    *gm_out = gm;
}

static void stamp_g(vt_mat *J, int p, int m, double g) {
    if (g == 0.0) {
        return;
    }
    if (p > 0) {
        vt_mat_add(J, p - 1, p - 1, g);
    }
    if (m > 0) {
        vt_mat_add(J, m - 1, m - 1, g);
    }
    if (p > 0 && m > 0) {
        vt_mat_add(J, p - 1, m - 1, -g);
        vt_mat_add(J, m - 1, p - 1, -g);
    }
}

static void stamp_cg(vt_cmat *J, int p, int m, double gr, double gi) {
    if (p > 0) {
        vt_cmat_add(J, p - 1, p - 1, gr, gi);
    }
    if (m > 0) {
        vt_cmat_add(J, m - 1, m - 1, gr, gi);
    }
    if (p > 0 && m > 0) {
        vt_cmat_add(J, p - 1, m - 1, -gr, -gi);
        vt_cmat_add(J, m - 1, p - 1, -gr, -gi);
    }
}

vt_mna *vt_mna_new(void) {
    vt_mna *s = (vt_mna *)calloc(1, sizeof(vt_mna));
    if (!s) {
        return NULL;
    }
    s->names = (char **)calloc(1, sizeof(char *));
    if (!s->names) {
        free(s);
        return NULL;
    }
    s->names[0] = strdup("GND");
    if (!s->names[0]) {
        free(s->names);
        free(s);
        return NULL;
    }
    s->node_cap = 1;
    s->node_count = 1;
    return s;
}

void vt_mna_free(vt_mna *s) {
    int i;
    if (!s) {
        return;
    }
    for (i = 0; i < s->node_count; i++) {
        free(s->names[i]);
    }
    free(s->names);
    free(s->elems);
    free(s->v_dc);
    free(s->hist_c_v);
    free(s->hist_c_i);
    free(s->hist_l_v);
    free(s->hist_l_i);
    free(s);
}

int vt_mna_add_node(vt_mna *s, const char *name) {
    int i;
    const char *want = name ? name : "";

    if (!s) {
        return -1;
    }
    for (i = 1; i < s->node_count; i++) {
        if (strcmp(s->names[i], want) == 0) {
            return i;
        }
    }
    if (s->node_count >= s->node_cap) {
        int ncap = s->node_cap * 2;
        char **nn = (char **)realloc(s->names, sizeof(char *) * (size_t)ncap);
        if (!nn) {
            return -1;
        }
        s->names = nn;
        s->node_cap = ncap;
    }
    s->names[s->node_count] = strdup(want);
    if (!s->names[s->node_count]) {
        return -1;
    }
    return s->node_count++;
}

int vt_mna_node_count(const vt_mna *s) {
    return s ? s->node_count : 0;
}

const char *vt_mna_node_name(const vt_mna *s, int idx) {
    if (!s || idx < 0 || idx >= s->node_count) {
        return NULL;
    }
    return s->names[idx];
}

int vt_mna_add_elem(vt_mna *s, const vt_mna_elem *e) {
    if (!s || !e) {
        return -1;
    }
    if (e->n_p < 0 || e->n_p >= s->node_count) {
        return -1;
    }
    if (e->n_m < 0 || e->n_m >= s->node_count) {
        return -1;
    }
    switch (e->kind) {
    case VT_MNA_R:
        if (e->val <= 0.0) return -1;
        break;
    case VT_MNA_VSRC:
    case VT_MNA_ISRC:
        break;
    case VT_MNA_C:
        if (e->val < 0.0) return -1;
        break;
    case VT_MNA_L:
        if (e->val <= 0.0) return -1;
        break;
    case VT_MNA_DIODE:
    case VT_MNA_LED:
        if (e->isat <= 0.0 || e->n_exp <= 0.0 || e->rs < 0.0) return -1;
        break;
    case VT_MNA_NMOS:
        if (e->kn <= 0.0 || e->lambda < 0.0) return -1;
        if (e->n_g <= 0 || e->n_g >= s->node_count) return -1;
        break;
    case VT_MNA_LDO:
        if (e->ron <= 0.0 || e->iq < 0.0) return -1;
        if (e->n_g <= 0 || e->n_g >= s->node_count) return -1;
        break;
    default:
        return -1;
    }
    if (s->elem_count >= s->elem_cap) {
        int ecap = s->elem_cap ? s->elem_cap * 2 : 8;
        vt_mna_elem *ne = (vt_mna_elem *)realloc(s->elems,
                                                 sizeof(vt_mna_elem) * (size_t)ecap);
        if (!ne) {
            return -1;
        }
        s->elems = ne;
        s->elem_cap = ecap;
    }
    s->elems[s->elem_count] = *e;
    return s->elem_count++;
}

int vt_mna_elem_count(const vt_mna *s) {
    return s ? s->elem_count : 0;
}

int vt_mna_set_elem_val(vt_mna *s, int idx, double val) {
    if (!s || idx < 0 || idx >= s->elem_count) {
        return -1;
    }
    s->elems[idx].val = val;
    return 0;
}

const vt_mna_elem *vt_mna_elem_at(const vt_mna *s, int idx) {
    if (!s || idx < 0 || idx >= s->elem_count) {
        return NULL;
    }
    return &s->elems[idx];
}

int vt_mna_set_elem_ac(vt_mna *s, int idx, double mag, double phase_rad) {
    if (!s || idx < 0 || idx >= s->elem_count) {
        return -1;
    }
    if (s->elems[idx].kind != VT_MNA_VSRC && s->elems[idx].kind != VT_MNA_ISRC) {
        return -1;
    }
    s->elems[idx].ac_mag = mag;
    s->elems[idx].ac_phase = phase_rad;
    return 0;
}

int vt_mna_elem_current(const vt_mna *s, int idx, const double *v,
                        double *i_out) {
    const vt_mna_elem *e;
    double vp, vm;

    if (!s || !v || !i_out || idx < 0 || idx >= s->elem_count) {
        return -1;
    }
    e = &s->elems[idx];
    vp = v[e->n_p];
    vm = v[e->n_m];
    switch (e->kind) {
    case VT_MNA_R:
        *i_out = (vp - vm) / e->val;
        return 0;
    case VT_MNA_C:
    case VT_MNA_L:
        *i_out = 0.0;
        return 0;
    case VT_MNA_DIODE:
    case VT_MNA_LED: {
        double g;
        *i_out = diode_i_g(vp - vm, e, &g);
        return 0;
    }
    case VT_MNA_NMOS: {
        double id, gds, gm;
        nmos_model(e, v[e->n_g] - vm, vp - vm, &id, &gds, &gm);
        *i_out = id;
        return 0;
    }
    default:
        return -1;
    }
}

void vt_mna_set_step_hook(vt_mna *s, vt_mna_step_fn fn, void *user_data) {
    if (!s) {
        return;
    }
    s->step_fn = fn;
    s->step_user = user_data;
}

/* Shared DC/transient stamping of one element into F and J. The DC and
   transient systems differ only in how C and L are handled, which the
   callers stamp themselves before calling this for the shared kinds. */
static void stamp_elem_dc(vt_mna *s, const double *x, int nv,
                          const int *bmap, int e, double *F, vt_mat *J) {
    const vt_mna_elem *el = &s->elems[e];
    int p = el->n_p, m = el->n_m;
    int rp = p - 1, rm = m - 1;

    switch (el->kind) {
    case VT_MNA_R: {
        double g = 1.0 / el->val;
        double v = node_v(x, p) - node_v(x, m);
        if (rp >= 0) F[rp] += g * v;
        if (rm >= 0) F[rm] -= g * v;
        stamp_g(J, p, m, g);
        break;
    }
    case VT_MNA_VSRC: {
        int b = bmap[e];
        double ib = x[nv + b];
        if (rp >= 0) {
            F[rp] += ib;
            vt_mat_add(J, rp, nv + b, 1.0);
        }
        if (rm >= 0) {
            F[rm] -= ib;
            vt_mat_add(J, rm, nv + b, -1.0);
        }
        {
            int r = nv + b;
            F[r] = node_v(x, p) - node_v(x, m) - el->val;
            if (rp >= 0) vt_mat_add(J, r, rp, 1.0);
            if (rm >= 0) vt_mat_add(J, r, rm, -1.0);
        }
        break;
    }
    case VT_MNA_ISRC:
        if (rp >= 0) F[rp] -= el->val;
        if (rm >= 0) F[rm] += el->val;
        break;
    case VT_MNA_DIODE:
    case VT_MNA_LED: {
        double g, id;
        double v = node_v(x, p) - node_v(x, m);
        id = diode_i_g(v, el, &g);
        if (rp >= 0) F[rp] += id;
        if (rm >= 0) F[rm] -= id;
        stamp_g(J, p, m, g);
        break;
    }
    case VT_MNA_NMOS: {
        double vg = node_v(x, el->n_g);
        double id, gds, gm;
        nmos_model(el, vg - node_v(x, m), node_v(x, p) - node_v(x, m),
                   &id, &gds, &gm);
        if (rp >= 0) F[rp] += id;
        if (rm >= 0) F[rm] -= id;
        stamp_g(J, p, m, gds);
        if (el->n_g > 0) {
            int rg = el->n_g - 1;
            if (rp >= 0) vt_mat_add(J, rp, rg, gm);
            if (rm >= 0) vt_mat_add(J, rm, rg, -gm);
        }
        break;
    }
    case VT_MNA_LDO: {
        int b = bmap[e];
        double io = x[nv + b];
        double v_sense = node_v(x, el->n_g) - node_v(x, m);
        double vset_eff = (v_sense < el->vset) ? v_sense : el->vset;
        if (rp >= 0) {
            F[rp] += io;
            vt_mat_add(J, rp, nv + b, 1.0);
        }
        if (rm >= 0) {
            F[rm] -= io;
            vt_mat_add(J, rm, nv + b, -1.0);
        }
        {
            int r = nv + b;
            F[r] = node_v(x, p) - node_v(x, m) - vset_eff;
            if (rp >= 0) vt_mat_add(J, r, rp, 1.0);
            if (rm >= 0) vt_mat_add(J, r, rm, -1.0);
            if (el->n_g > 0 && v_sense < el->vset) {
                vt_mat_add(J, r, el->n_g - 1, -1.0);
            }
        }
        /* quiescent input current drawn from the sense node */
        if (el->n_g > 0) F[el->n_g - 1] += el->iq;
        if (rm >= 0) F[rm] -= el->iq;
        break;
    }
    default:
        break;
    }
}

/* DC system: capacitors are open, inductors are shorts (extra branch
   current unknowns with a zero-volt constraint). */
static void dc_build(vt_mna *s, const double *x, int nv,
                     const int *bmap, double *F, vt_mat *J) {
    int i, e;

    vt_mat_zero(J);
    for (i = 0; i < nv; i++) {
        F[i] = VT_MNA_GMIN * x[i];
        vt_mat_add(J, i, i, VT_MNA_GMIN);
    }
    for (e = 0; e < s->elem_count; e++) {
        const vt_mna_elem *el = &s->elems[e];
        if (el->kind == VT_MNA_L) {
            int b = bmap[e];
            int rp = el->n_p - 1, rm = el->n_m - 1;
            int r = nv + b;
            double ib = x[nv + b];
            if (rp >= 0) {
                F[rp] += ib;
                vt_mat_add(J, rp, r, 1.0);
            }
            if (rm >= 0) {
                F[rm] -= ib;
                vt_mat_add(J, rm, r, -1.0);
            }
            F[r] = node_v(x, el->n_p) - node_v(x, el->n_m);
            if (rp >= 0) vt_mat_add(J, r, rp, 1.0);
            if (rm >= 0) vt_mat_add(J, r, rm, -1.0);
            continue;
        }
        if (el->kind == VT_MNA_C) {
            continue;
        }
        stamp_elem_dc(s, x, nv, bmap, e, F, J);
    }
}

/* Damped Newton solve of the DC system. x holds the node voltages
   (x[0] = node 1) followed by the branch currents mapped by bmap, which
   assigns slots to VSRC, L and LDO elements. */
static int dc_newton(vt_mna *s, int nv, int nb, const int *bmap, double *x,
                     int *iters) {
    int n = nv + nb, i, iter = 0, ret = -1;
    double *F = NULL, *dx = NULL, *rhs = NULL;
    vt_mat *J = NULL;

    F = (double *)calloc((size_t)n, sizeof(double));
    dx = (double *)calloc((size_t)n, sizeof(double));
    rhs = (double *)calloc((size_t)n, sizeof(double));
    J = vt_mat_new(n, n);
    if (!F || !dx || !rhs || !J) {
        goto done;
    }
    for (; iter < VT_MNA_MAX_ITER; iter++) {
        double mx = 0.0, scale, res = 0.0;

        dc_build(s, x, nv, bmap, F, J);
        for (i = 0; i < n; i++) {
            rhs[i] = -F[i];
        }
        if (vt_mat_lu_factor(J) != 0) {
            goto done;
        }
        if (vt_mat_lu_solve(J, rhs, dx) != 0) {
            goto done;
        }
        for (i = 0; i < n; i++) {
            double a = fabs(dx[i]);
            if (a > mx) {
                mx = a;
            }
        }
        scale = (mx > VT_MNA_STEP_LIMIT) ? VT_MNA_STEP_LIMIT / mx : 1.0;
        for (i = 0; i < n; i++) {
            x[i] += scale * dx[i];
        }
        dc_build(s, x, nv, bmap, F, J);
        for (i = 0; i < n; i++) {
            double a = fabs(F[i]);
            if (a > res) {
                res = a;
            }
        }
        if (res < VT_MNA_RES_TOL) {
            ret = 0;
            iter++;
            break;
        }
    }
done:
    if (iters) {
        *iters = iter;
    }
    free(F);
    free(dx);
    free(rhs);
    vt_mat_free(J);
    return ret;
}

int vt_mna_dc_op(vt_mna *s, double *v_out, int *iters) {
    int nv, nb, i, e, iter = 0, ret;
    int *bmap = NULL;
    double *x = NULL;

    if (!s || !v_out) {
        return -1;
    }
    nv = s->node_count - 1;
    if (nv <= 0) {
        v_out[0] = 0.0;
        if (iters) *iters = 0;
        return 0;
    }
    nb = 0;
    for (e = 0; e < s->elem_count; e++) {
        int k = s->elems[e].kind;
        if (k == VT_MNA_VSRC || k == VT_MNA_L || k == VT_MNA_LDO) {
            nb++;
        }
    }
    bmap = (int *)malloc(sizeof(int) * (size_t)(s->elem_count > 0 ? s->elem_count : 1));
    x = (double *)calloc((size_t)(nv + nb), sizeof(double));
    if (!bmap || !x) {
        free(bmap);
        free(x);
        return -1;
    }
    {
        int b = 0;
        for (e = 0; e < s->elem_count; e++) {
            int k = s->elems[e].kind;
            if (k == VT_MNA_VSRC || k == VT_MNA_L || k == VT_MNA_LDO) {
                bmap[e] = b++;
            } else {
                bmap[e] = -1;
            }
        }
    }
    ret = dc_newton(s, nv, nb, bmap, x, &iter);
    if (ret == 0) {
        v_out[0] = 0.0;
        for (i = 0; i < nv; i++) {
            v_out[i + 1] = x[i];
        }
        free(s->v_dc);
        s->v_dc = (double *)malloc(sizeof(double) * (size_t)s->node_count);
        if (s->v_dc) {
            s->v_dc[0] = 0.0;
            for (i = 0; i < nv; i++) {
                s->v_dc[i + 1] = x[i];
            }
        }
    }
    if (iters) {
        *iters = iter;
    }
    free(bmap);
    free(x);
    return ret;
}

int vt_mna_ac_sweep(vt_mna *s, double f0, double f1, int n_points,
                    double *freqs, double *mag_db, double *phase_deg) {
    int nv, nb, n, i, e, ret = -1;
    int *bmap = NULL;
    vt_cmat *J = NULL;
    vt_cdx *rhs = NULL, *sol = NULL;

    if (!s || !freqs || !mag_db || !phase_deg) {
        return -1;
    }
    if (!(f0 > 0.0) || f1 < f0 || n_points < 1) {
        return -1;
    }
    nv = s->node_count - 1;
    if (nv <= 0) {
        return -1;
    }
    if (!s->v_dc) {
        int it;
        double *tmp = (double *)malloc(sizeof(double) * (size_t)s->node_count);
        if (!tmp) {
            return -1;
        }
        if (vt_mna_dc_op(s, tmp, &it) != 0) {
            free(tmp);
            return -1;
        }
        free(tmp);
    }
    /* the LDO is linearized as its output resistance here, no branch unknown */
    nb = 0;
    for (e = 0; e < s->elem_count; e++) {
        if (s->elems[e].kind == VT_MNA_VSRC) {
            nb++;
        }
    }
    n = nv + nb;
    bmap = (int *)malloc(sizeof(int) * (size_t)(s->elem_count > 0 ? s->elem_count : 1));
    J = vt_cmat_new(n, n);
    rhs = (vt_cdx *)calloc((size_t)n, sizeof(vt_cdx));
    sol = (vt_cdx *)calloc((size_t)n, sizeof(vt_cdx));
    if (!bmap || !J || !rhs || !sol) {
        goto done;
    }
    {
        int b = 0;
        for (e = 0; e < s->elem_count; e++) {
            bmap[e] = (s->elems[e].kind == VT_MNA_VSRC) ? b++ : -1;
        }
    }

    for (i = 0; i < n_points; i++) {
        double f = (n_points == 1)
                       ? f0
                       : f0 * pow(f1 / f0, (double)i / (double)(n_points - 1));
        double w = VT_TWO_PI * f;
        int j;

        vt_cmat_zero(J);
        for (j = 0; j < n; j++) {
            rhs[j].re = 0.0;
            rhs[j].im = 0.0;
        }
        /* Gmin on every node keeps floating nets solvable, as in DC */
        for (j = 0; j < nv; j++) {
            vt_cmat_add(J, j, j, VT_MNA_GMIN, 0.0);
        }
        for (e = 0; e < s->elem_count; e++) {
            const vt_mna_elem *el = &s->elems[e];
            int p = el->n_p, m = el->n_m;
            int rp = p - 1, rm = m - 1;

            switch (el->kind) {
            case VT_MNA_R:
                stamp_cg(J, p, m, 1.0 / el->val, 0.0);
                break;
            case VT_MNA_C:
                stamp_cg(J, p, m, 0.0, w * el->val);
                break;
            case VT_MNA_L:
                stamp_cg(J, p, m, 0.0, -1.0 / (w * el->val));
                break;
            case VT_MNA_DIODE:
            case VT_MNA_LED: {
                double g;
                diode_i_g(s->v_dc[p] - s->v_dc[m], el, &g);
                stamp_cg(J, p, m, g, 0.0);
                break;
            }
            case VT_MNA_NMOS: {
                double id, gds, gm;
                nmos_model(el,
                           s->v_dc[el->n_g] - s->v_dc[m],
                           s->v_dc[p] - s->v_dc[m],
                           &id, &gds, &gm);
                stamp_cg(J, p, m, gds, 0.0);
                if (el->n_g > 0) {
                    if (rp >= 0) vt_cmat_add(J, rp, el->n_g - 1, gm, 0.0);
                    if (rm >= 0) vt_cmat_add(J, rm, el->n_g - 1, -gm, 0.0);
                }
                break;
            }
            case VT_MNA_LDO:
                /* regulated rail is stiff in small signal: output resistance only */
                stamp_cg(J, p, m, 1.0 / el->ron, 0.0);
                break;
            case VT_MNA_VSRC: {
                int b = bmap[e];
                double ac_re = el->ac_mag * cos(el->ac_phase);
                double ac_im = el->ac_mag * sin(el->ac_phase);
                if (rp >= 0) vt_cmat_add(J, rp, nv + b, 1.0, 0.0);
                if (rm >= 0) vt_cmat_add(J, rm, nv + b, -1.0, 0.0);
                {
                    int r = nv + b;
                    if (rp >= 0) vt_cmat_add(J, r, rp, 1.0, 0.0);
                    if (rm >= 0) vt_cmat_add(J, r, rm, -1.0, 0.0);
                    rhs[r].re = ac_re;
                    rhs[r].im = ac_im;
                }
                break;
            }
            case VT_MNA_ISRC: {
                double ac_re = el->ac_mag * cos(el->ac_phase);
                double ac_im = el->ac_mag * sin(el->ac_phase);
                if (rp >= 0) {
                    rhs[rp].re += ac_re;
                    rhs[rp].im += ac_im;
                }
                if (rm >= 0) {
                    rhs[rm].re -= ac_re;
                    rhs[rm].im -= ac_im;
                }
                break;
            }
            default:
                break;
            }
        }
        if (vt_cmat_lu_factor(J) != 0) {
            goto done;
        }
        if (vt_cmat_lu_solve(J, rhs, sol) != 0) {
            goto done;
        }
        freqs[i] = f;
        for (j = 0; j < s->node_count; j++) {
            double vr = (j == 0) ? 0.0 : sol[j - 1].re;
            double vi = (j == 0) ? 0.0 : sol[j - 1].im;
            double mag = hypot(vr, vi);
            if (mag < 1e-300) {
                mag = 1e-300;
            }
            mag_db[(size_t)i * s->node_count + j] = 20.0 * log10(mag);
            phase_deg[(size_t)i * s->node_count + j] =
                atan2(vi, vr) * 180.0 / 3.14159265358979323846;
        }
    }
    ret = 0;
done:
    free(bmap);
    vt_cmat_free(J);
    free(rhs);
    free(sol);
    return ret;
}

static int ensure_hist(vt_mna *s) {
    size_t n = (size_t)(s->elem_count > 0 ? s->elem_count : 1);

    free(s->hist_c_v);
    free(s->hist_c_i);
    free(s->hist_l_v);
    free(s->hist_l_i);
    s->hist_c_v = (double *)calloc(n, sizeof(double));
    s->hist_c_i = (double *)calloc(n, sizeof(double));
    s->hist_l_v = (double *)calloc(n, sizeof(double));
    s->hist_l_i = (double *)calloc(n, sizeof(double));
    return (s->hist_c_v && s->hist_c_i && s->hist_l_v && s->hist_l_i) ? 0 : -1;
}

/* Transient companion stamping of C and L. Trapezoidal rule:
   capacitor  i_n = (2C/h)(v_n - v_prev) - i_prev
   inductor    i_n = (h/2L)(v_n + v_prev) + i_prev
   both reduce to a conductance plus a history current source. */
static void tran_build(vt_mna *s, const double *x, int nv,
                       const int *bmap, double h, double *F, vt_mat *J) {
    int i, e;

    vt_mat_zero(J);
    for (i = 0; i < nv; i++) {
        F[i] = VT_MNA_GMIN * x[i];
        vt_mat_add(J, i, i, VT_MNA_GMIN);
    }
    for (e = 0; e < s->elem_count; e++) {
        const vt_mna_elem *el = &s->elems[e];
        int p = el->n_p, m = el->n_m;
        int rp = p - 1, rm = m - 1;

        if (el->kind == VT_MNA_C) {
            double g = 2.0 * el->val / h;
            double ih = -g * s->hist_c_v[e] - s->hist_c_i[e];
            double v = node_v(x, p) - node_v(x, m);
            if (rp >= 0) F[rp] += g * v + ih;
            if (rm >= 0) F[rm] -= g * v + ih;
            stamp_g(J, p, m, g);
            continue;
        }
        if (el->kind == VT_MNA_L) {
            double g = h / (2.0 * el->val);
            double ih = s->hist_l_i[e] + g * s->hist_l_v[e];
            double v = node_v(x, p) - node_v(x, m);
            if (rp >= 0) F[rp] += g * v + ih;
            if (rm >= 0) F[rm] -= g * v + ih;
            stamp_g(J, p, m, g);
            continue;
        }
        stamp_elem_dc(s, x, nv, bmap, e, F, J);
    }
}

/* t0 system: capacitors are stamped as v0 voltage sources and inductors
   as i0 current sources so initial conditions are honored exactly. */
static void tran_build_ic(vt_mna *s, const double *x, int nv,
                          const int *bmap, double *F, vt_mat *J) {
    int i, e;

    vt_mat_zero(J);
    for (i = 0; i < nv; i++) {
        F[i] = VT_MNA_GMIN * x[i];
        vt_mat_add(J, i, i, VT_MNA_GMIN);
    }
    for (e = 0; e < s->elem_count; e++) {
        const vt_mna_elem *el = &s->elems[e];
        int p = el->n_p, m = el->n_m;
        int rp = p - 1, rm = m - 1;

        if (el->kind == VT_MNA_C) {
            int b = bmap[e];
            double ib = x[nv + b];
            if (rp >= 0) {
                F[rp] += ib;
                vt_mat_add(J, rp, nv + b, 1.0);
            }
            if (rm >= 0) {
                F[rm] -= ib;
                vt_mat_add(J, rm, nv + b, -1.0);
            }
            {
                int r = nv + b;
                F[r] = node_v(x, p) - node_v(x, m) - el->v0;
                if (rp >= 0) vt_mat_add(J, r, rp, 1.0);
                if (rm >= 0) vt_mat_add(J, r, rm, -1.0);
            }
            continue;
        }
        if (el->kind == VT_MNA_L) {
            if (rp >= 0) F[rp] += el->i0;
            if (rm >= 0) F[rm] -= el->i0;
            continue;
        }
        /* R, VSRC, ISRC, diodes, NMOS and LDO stamp identically at t0 */
        stamp_elem_dc(s, x, nv, bmap, e, F, J);
    }
}

/* Newton solve of the t0 system; returns 0 when the residual falls below
   tolerance, -1 on a singular Jacobian or exhausted iterations. */
static int ic_solve(vt_mna *s, int nv, int n_ic, const int *bmap_ic,
                    double *xic, double *Fic, double *dxic, double *rhsic,
                    vt_mat *Jic) {
    int i, iter;

    for (iter = 0; iter < VT_MNA_MAX_ITER; iter++) {
        double mx = 0.0, scale, res = 0.0;

        tran_build_ic(s, xic, nv, bmap_ic, Fic, Jic);
        for (i = 0; i < n_ic; i++) {
            rhsic[i] = -Fic[i];
        }
        if (vt_mat_lu_factor(Jic) != 0) {
            return -1;
        }
        if (vt_mat_lu_solve(Jic, rhsic, dxic) != 0) {
            return -1;
        }
        for (i = 0; i < n_ic; i++) {
            double a = fabs(dxic[i]);
            if (a > mx) {
                mx = a;
            }
        }
        scale = (mx > VT_MNA_STEP_LIMIT) ? VT_MNA_STEP_LIMIT / mx : 1.0;
        for (i = 0; i < n_ic; i++) {
            xic[i] += scale * dxic[i];
        }
        tran_build_ic(s, xic, nv, bmap_ic, Fic, Jic);
        for (i = 0; i < n_ic; i++) {
            double a = fabs(Fic[i]);
            if (a > res) {
                res = a;
            }
        }
        if (res < VT_MNA_RES_TOL) {
            return 0;
        }
    }
    return -1;
}

int vt_mna_transient(vt_mna *s, double t0, double t1, double dt,
                     double *t_arr, double *v_arr) {
    int nv, nb, n, n_steps, i, e, step, iter, ret = -1;
    int *bmap = NULL;
    double *x = NULL, *F = NULL, *dx = NULL, *rhs = NULL;
    vt_mat *J = NULL;

    if (!s || !t_arr || !v_arr) {
        return -1;
    }
    if (!(dt > 0.0) || !(t1 > t0)) {
        return -1;
    }
    n_steps = (int)ceil((t1 - t0) / dt - 1e-9);
    if (n_steps < 1) {
        return -1;
    }
    nv = s->node_count - 1;
    if (nv <= 0) {
        return -1;
    }
    if (ensure_hist(s) != 0) {
        return -1;
    }

    nb = 0;
    for (e = 0; e < s->elem_count; e++) {
        int k = s->elems[e].kind;
        if (k == VT_MNA_VSRC || k == VT_MNA_LDO) {
            nb++;
        }
    }
    n = nv + nb;
    bmap = (int *)malloc(sizeof(int) * (size_t)(s->elem_count > 0 ? s->elem_count : 1));
    x = (double *)calloc((size_t)n, sizeof(double));
    F = (double *)calloc((size_t)n, sizeof(double));
    dx = (double *)calloc((size_t)n, sizeof(double));
    rhs = (double *)calloc((size_t)n, sizeof(double));
    J = vt_mat_new(n, n);
    if (!bmap || !x || !F || !dx || !rhs || !J) {
        goto done;
    }
    {
        int b = 0;
        for (e = 0; e < s->elem_count; e++) {
            int k = s->elems[e].kind;
            bmap[e] = (k == VT_MNA_VSRC || k == VT_MNA_LDO) ? b++ : -1;
        }
    }

    /* t0: solve with initial-condition stamps, then seed histories. When
       the explicit initial conditions conflict with the network (a
       capacitor at v0 across an ideal rail) the DC operating point is
       taken as the initial state instead: the circuit then starts in
       steady state. */
    {
        int ok, nc = 0, n_ic;
        vt_mat *Jic = NULL;
        double *xic = NULL, *Fic = NULL, *dxic = NULL, *rhsic = NULL;
        int *bmap_ic = NULL;
        size_t ne = (size_t)(s->elem_count > 0 ? s->elem_count : 1);

        for (e = 0; e < s->elem_count; e++) {
            if (s->elems[e].kind == VT_MNA_C) {
                nc++;
            }
        }
        n_ic = n + nc;
        Jic = vt_mat_new(n_ic, n_ic);
        xic = (double *)calloc((size_t)n_ic, sizeof(double));
        Fic = (double *)calloc((size_t)n_ic, sizeof(double));
        dxic = (double *)calloc((size_t)n_ic, sizeof(double));
        rhsic = (double *)calloc((size_t)n_ic, sizeof(double));
        bmap_ic = (int *)malloc(sizeof(int) * ne);
        if (!Jic || !xic || !Fic || !dxic || !rhsic || !bmap_ic) {
            free(Jic); free(xic); free(Fic); free(dxic); free(rhsic); free(bmap_ic);
            goto done;
        }
        {
            int cslot = 0;
            for (e = 0; e < s->elem_count; e++) {
                int k = s->elems[e].kind;
                if (k == VT_MNA_VSRC || k == VT_MNA_C || k == VT_MNA_LDO) {
                    bmap_ic[e] = cslot++;
                } else {
                    bmap_ic[e] = -1;
                }
            }
        }
        ok = ic_solve(s, nv, n_ic, bmap_ic, xic, Fic, dxic, rhsic, Jic);
        if (ok == 0) {
            t_arr[0] = t0;
            v_arr[0] = 0.0;
            for (i = 0; i < nv; i++) {
                v_arr[i + 1] = xic[i];
                x[i] = xic[i];
            }
            for (e = 0; e < s->elem_count; e++) {
                int k = s->elems[e].kind;
                const vt_mna_elem *el = &s->elems[e];
                if (k == VT_MNA_C) {
                    /* stamped as a v0 source: its solved branch current is
                       the true t0 capacitor current */
                    s->hist_c_v[e] = el->v0;
                    s->hist_c_i[e] = xic[nv + bmap_ic[e]];
                } else if (k == VT_MNA_L) {
                    s->hist_l_v[e] = node_v(xic, el->n_p) - node_v(xic, el->n_m);
                    s->hist_l_i[e] = el->i0;
                } else if (k == VT_MNA_VSRC || k == VT_MNA_LDO) {
                    x[nv + bmap[e]] = xic[nv + bmap_ic[e]];
                }
            }
        } else {
            int nb_dc = 0;
            int *bmap_dc = (int *)malloc(sizeof(int) * ne);
            double *xdc = NULL;
            for (e = 0; e < s->elem_count; e++) {
                int k = s->elems[e].kind;
                if (k == VT_MNA_VSRC || k == VT_MNA_L || k == VT_MNA_LDO) {
                    nb_dc++;
                }
            }
            xdc = (double *)calloc((size_t)(nv + nb_dc), sizeof(double));
            ok = -1;
            if (bmap_dc && xdc) {
                int b = 0;
                for (e = 0; e < s->elem_count; e++) {
                    int k = s->elems[e].kind;
                    bmap_dc[e] = (k == VT_MNA_VSRC || k == VT_MNA_L ||
                                  k == VT_MNA_LDO)
                                     ? b++
                                     : -1;
                }
                ok = dc_newton(s, nv, nb_dc, bmap_dc, xdc, &iter);
            }
            if (ok == 0) {
                t_arr[0] = t0;
                v_arr[0] = 0.0;
                for (i = 0; i < nv; i++) {
                    v_arr[i + 1] = xdc[i];
                    x[i] = xdc[i];
                }
                for (e = 0; e < s->elem_count; e++) {
                    int k = s->elems[e].kind;
                    const vt_mna_elem *el = &s->elems[e];
                    double v_el = node_v(xdc, el->n_p) -
                                  node_v(xdc, el->n_m);
                    if (k == VT_MNA_C) {
                        s->hist_c_v[e] = v_el;
                        s->hist_c_i[e] = 0.0;
                    } else if (k == VT_MNA_L) {
                        s->hist_l_v[e] = v_el;
                        s->hist_l_i[e] = xdc[nv + bmap_dc[e]];
                    } else if (k == VT_MNA_VSRC || k == VT_MNA_LDO) {
                        x[nv + bmap[e]] = xdc[nv + bmap_dc[e]];
                    }
                }
            }
            free(bmap_dc);
            free(xdc);
        }
        free(Jic); free(xic); free(Fic); free(dxic); free(rhsic); free(bmap_ic);
        if (ok != 0) {
            goto done;
        }
    }

    for (step = 1; step <= n_steps; step++) {
        int ok = -1;
        iter = 0;
        /* Let co-simulation update time-varying sources before stamping
           this step; the value stays constant across the Newton loop. */
        if (s->step_fn) {
            s->step_fn(s->step_user, step, t0 + step * dt);
        }
        for (; iter < VT_MNA_TRAN_MAX_ITER; iter++) {
            double mx = 0.0, scale, res = 0.0;
            tran_build(s, x, nv, bmap, dt, F, J);
            for (i = 0; i < n; i++) {
                rhs[i] = -F[i];
            }
            if (vt_mat_lu_factor(J) != 0) {
                break;
            }
            if (vt_mat_lu_solve(J, rhs, dx) != 0) {
                break;
            }
            for (i = 0; i < n; i++) {
                double a = fabs(dx[i]);
                if (a > mx) {
                    mx = a;
                }
            }
            scale = (mx > VT_MNA_STEP_LIMIT) ? VT_MNA_STEP_LIMIT / mx : 1.0;
            for (i = 0; i < n; i++) {
                x[i] += scale * dx[i];
            }
            tran_build(s, x, nv, bmap, dt, F, J);
            for (i = 0; i < n; i++) {
                double a = fabs(F[i]);
                if (a > res) {
                    res = a;
                }
            }
            if (res < VT_MNA_RES_TOL) {
                ok = 0;
                break;
            }
        }
        if (ok != 0) {
            goto done;
        }
        /* update C and L histories from the solved step */
        for (e = 0; e < s->elem_count; e++) {
            const vt_mna_elem *el = &s->elems[e];
            if (el->kind == VT_MNA_C) {
                double g = 2.0 * el->val / dt;
                double ih = -g * s->hist_c_v[e] - s->hist_c_i[e];
                double v = node_v(x, el->n_p) - node_v(x, el->n_m);
                s->hist_c_v[e] = v;
                s->hist_c_i[e] = g * v + ih;
            } else if (el->kind == VT_MNA_L) {
                double g = dt / (2.0 * el->val);
                double ih = s->hist_l_i[e] + g * s->hist_l_v[e];
                double v = node_v(x, el->n_p) - node_v(x, el->n_m);
                s->hist_l_v[e] = v;
                s->hist_l_i[e] = g * v + ih;
            }
        }
        t_arr[step] = t0 + step * dt;
        v_arr[(size_t)step * s->node_count] = 0.0;
        for (i = 0; i < nv; i++) {
            v_arr[(size_t)step * s->node_count + i + 1] = x[i];
        }
    }
    ret = n_steps;
done:
    free(bmap);
    free(x);
    free(F);
    free(dx);
    free(rhs);
    vt_mat_free(J);
    return ret;
}