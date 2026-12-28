#include "thermal.h"

#include <math.h>
#include <stdlib.h>

/* SOR over-relaxation factor for the diffusion sweep; values above 2
   diverge on this grid topology. */
#define VT_THERMAL_SOR_OMEGA 1.8

struct vt_thermal {
    int nx;
    int ny;
    double cell;
    double k;
    double h;
    double t_amb;
    double thick;
    double *T;
    double *power;
};

vt_thermal *vt_thermal_new(int nx, int ny, double cell_m) {
    vt_thermal *th;
    size_t n, i;

    if (nx < 1 || ny < 1 || !(cell_m > 0.0)) {
        return NULL;
    }
    th = (vt_thermal *)calloc(1, sizeof(vt_thermal));
    if (!th) {
        return NULL;
    }
    th->nx = nx;
    th->ny = ny;
    th->cell = cell_m;
    th->k = 1.0;
    th->h = 10.0;
    th->t_amb = 25.0;
    th->thick = 1.6e-3;
    th->T = (double *)calloc((size_t)nx * (size_t)ny, sizeof(double));
    th->power = (double *)calloc((size_t)nx * (size_t)ny, sizeof(double));
    if (!th->T || !th->power) {
        free(th->T);
        free(th->power);
        free(th);
        return NULL;
    }
    n = (size_t)nx * (size_t)ny;
    for (i = 0; i < n; i++) {
        th->T[i] = th->t_amb;
    }
    return th;
}

void vt_thermal_free(vt_thermal *th) {
    if (!th) {
        return;
    }
    free(th->T);
    free(th->power);
    free(th);
}

int vt_thermal_set_env(vt_thermal *th, double k, double h, double t_amb,
                       double thick_m) {
    if (!th || !(k > 0.0) || !(h >= 0.0) || !(thick_m > 0.0) ||
        !isfinite(t_amb)) {
        return -1;
    }
    th->k = k;
    th->h = h;
    th->t_amb = t_amb;
    th->thick = thick_m;
    return 0;
}

int vt_thermal_add_power(vt_thermal *th, int ix, int iy, double watts) {
    if (!th || ix < 0 || ix >= th->nx || iy < 0 || iy >= th->ny) {
        return -1;
    }
    th->power[(size_t)iy * th->nx + ix] += watts;
    return 0;
}

/* Steady-state balance of one cell. Conduction between neighbouring
   cells carries k*thick*(T_nb - T). Heat leaves by convection to
   ambient from the two board surfaces (2*h*cell^2) and from exposed
   edge faces (n_conv*h*cell*thick). The cell source q [W] enters
   directly. Solving the balance for T gives the update below. */
static double cell_update(const vt_thermal *th, int ix, int iy) {
    int nx = th->nx, ny = th->ny;
    int n_nb = 0, n_conv = 0;
    double sum_nb = 0.0;
    double q = th->power[(size_t)iy * nx + ix];
    double h_surf, denom, num;

    if (ix > 0) { sum_nb += th->T[(size_t)iy * nx + ix - 1]; n_nb++; }
    if (ix < nx - 1) { sum_nb += th->T[(size_t)iy * nx + ix + 1]; n_nb++; }
    if (iy > 0) { sum_nb += th->T[(size_t)(iy - 1) * nx + ix]; n_nb++; }
    if (iy < ny - 1) { sum_nb += th->T[(size_t)(iy + 1) * nx + ix]; n_nb++; }
    if (ix == 0) n_conv++;
    if (ix == nx - 1) n_conv++;
    if (iy == 0) n_conv++;
    if (iy == ny - 1) n_conv++;

    h_surf = 2.0 * th->h * th->cell * th->cell +
             (double)n_conv * th->h * th->cell * th->thick;
    denom = (double)n_nb * th->k * th->thick + h_surf;
    num = th->k * th->thick * sum_nb + q + h_surf * th->t_amb;
    return num / denom;
}

int vt_thermal_solve(vt_thermal *th, double tol_k, int max_iter, int *iters) {
    int sweep, ix, iy;

    if (!th || !(tol_k > 0.0) || max_iter < 1) {
        return -1;
    }
    for (sweep = 0; sweep < max_iter; sweep++) {
        double max_delta = 0.0;
        for (iy = 0; iy < th->ny; iy++) {
            for (ix = 0; ix < th->nx; ix++) {
                size_t idx = (size_t)iy * th->nx + ix;
                double t_new = cell_update(th, ix, iy);
                double t_sor = th->T[idx] +
                               VT_THERMAL_SOR_OMEGA * (t_new - th->T[idx]);
                double d = fabs(t_sor - th->T[idx]);
                th->T[idx] = t_sor;
                if (d > max_delta) {
                    max_delta = d;
                }
            }
        }
        if (iters) {
            *iters = sweep + 1;
        }
        if (max_delta < tol_k) {
            return 0;
        }
    }
    return -1;
}

double vt_thermal_temp(const vt_thermal *th, int ix, int iy) {
    if (!th || ix < 0 || ix >= th->nx || iy < 0 || iy >= th->ny) {
        return 0.0;
    }
    return th->T[(size_t)iy * th->nx + ix];
}

double vt_thermal_max(const vt_thermal *th, int *max_ix, int *max_iy) {
    int ix, iy;
    double t_max;

    if (!th) {
        return 0.0;
    }
    t_max = th->T[0];
    if (max_ix) *max_ix = 0;
    if (max_iy) *max_iy = 0;
    for (iy = 0; iy < th->ny; iy++) {
        for (ix = 0; ix < th->nx; ix++) {
            double t = th->T[(size_t)iy * th->nx + ix];
            if (t > t_max) {
                t_max = t;
                if (max_ix) *max_ix = ix;
                if (max_iy) *max_iy = iy;
            }
        }
    }
    return t_max;
}