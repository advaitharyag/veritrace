#ifndef VT_THERMAL_H
#define VT_THERMAL_H

#ifdef __cplusplus
extern "C" {
#endif

/* 2D steady-state PCB heat diffusion solver. The board is discretized
   into a square grid of cell_m cells. Each cell carries injected
   component power (W) at its footprint location and loses heat by
   convection to ambient temperature from the board surfaces and from
   exposed edge faces. */
typedef struct vt_thermal vt_thermal;

vt_thermal *vt_thermal_new(int nx, int ny, double cell_m);
void vt_thermal_free(vt_thermal *th);

/* Sets material and environment: k [W/mK] in-plane conductivity,
   h [W/m^2K] convection coefficient, t_amb [C] ambient temperature,
   thick_m board thickness. Returns 0 or -1 on invalid input. */
int vt_thermal_set_env(vt_thermal *th, double k, double h, double t_amb,
                       double thick_m);

/* Accumulates dissipation (W) into grid cell (ix, iy). Returns 0 or -1. */
int vt_thermal_add_power(vt_thermal *th, int ix, int iy, double watts);

/* SOR relaxation until the largest per-sweep cell change drops below
   tol_k [K] or max_iter sweeps are exhausted. The temperature field
   starts from its current values (ambient after vt_thermal_new).
   Returns 0 on convergence, -1 on failure or non-convergence.
   iters receives the number of sweeps used. */
int vt_thermal_solve(vt_thermal *th, double tol_k, int max_iter, int *iters);

/* Cell temperature [C]; 0.0 outside the grid. */
double vt_thermal_temp(const vt_thermal *th, int ix, int iy);

/* Hottest cell; its indices are written to max_ix/max_iy when provided. */
double vt_thermal_max(const vt_thermal *th, int *max_ix, int *max_iy);

#ifdef __cplusplus
}
#endif

#endif /* VT_THERMAL_H */