#include "matrix.h"
#include "mna.h"
#include "si_math.h"
#include "thermal.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

static int g_failures = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_failures++;                                               \
        }                                                               \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                    \
    do {                                                                         \
        double _a = (a), _b = (b);                                               \
        if (!(fabs(_a - _b) <= (tol))) {                                         \
            std::printf("FAIL %s:%d: %s vs %s: %.12g != %.12g (tol %.3g)\n",     \
                        __FILE__, __LINE__, #a, #b, _a, _b, (double)(tol));      \
            g_failures++;                                                        \
        }                                                                        \
    } while (0)

static void test_real_lu_solve(void) {
    /* x = [1,2,3] for A x = b with b = A x built below. */
    vt_mat *a = vt_mat_new(3, 3);
    double b[3] = {14.0, 14.0, 17.0};
    double x[3] = {0.0, 0.0, 0.0};

    vt_mat_set(a, 0, 0, 1.0);
    vt_mat_set(a, 0, 1, 2.0);
    vt_mat_set(a, 0, 2, 3.0);
    vt_mat_set(a, 1, 0, 0.0);
    vt_mat_set(a, 1, 1, 1.0);
    vt_mat_set(a, 1, 2, 4.0);
    vt_mat_set(a, 2, 0, 5.0);
    vt_mat_set(a, 2, 1, 6.0);
    vt_mat_set(a, 2, 2, 0.0);

    CHECK(vt_mat_lu_factor(a) == 0);
    CHECK(vt_mat_lu_solve(a, b, x) == 0);
    CHECK_NEAR(x[0], 1.0, 1e-12);
    CHECK_NEAR(x[1], 2.0, 1e-12);
    CHECK_NEAR(x[2], 3.0, 1e-12);
    vt_mat_free(a);
}

static void test_partial_pivoting(void) {
    /* Zero (1,1) entry forces a row swap during factorization. */
    vt_mat *a = vt_mat_new(2, 2);
    double b[2] = {2.0, 7.0};
    double x[2] = {0.0, 0.0};

    vt_mat_set(a, 0, 0, 0.0);
    vt_mat_set(a, 0, 1, 2.0);
    vt_mat_set(a, 1, 0, 3.0);
    vt_mat_set(a, 1, 1, 4.0);

    CHECK(vt_mat_lu_factor(a) == 0);
    CHECK(vt_mat_lu_solve(a, b, x) == 0);
    CHECK_NEAR(x[0], 1.0, 1e-12);
    CHECK_NEAR(x[1], 1.0, 1e-12);
    vt_mat_free(a);

    /* Solve before factorizing must fail, not corrupt memory. */
    a = vt_mat_new(2, 2);
    vt_mat_set(a, 0, 0, 1.0);
    vt_mat_set(a, 1, 1, 1.0);
    CHECK(vt_mat_lu_solve(a, b, x) == -1);
    vt_mat_free(a);
}

static void test_singular_detection(void) {
    vt_mat *a = vt_mat_new(2, 2);

    vt_mat_set(a, 0, 0, 1.0);
    vt_mat_set(a, 0, 1, 2.0);
    vt_mat_set(a, 1, 0, 2.0);
    vt_mat_set(a, 1, 1, 4.0);
    CHECK(vt_mat_lu_factor(a) == -1);

    vt_mat_zero(a);
    CHECK(vt_mat_lu_factor(a) == -1);
    vt_mat_free(a);
}

static void test_determinant(void) {
    vt_mat *a = vt_mat_new(3, 3);

    vt_mat_set(a, 0, 0, 1.0);
    vt_mat_set(a, 0, 1, 2.0);
    vt_mat_set(a, 0, 2, 3.0);
    vt_mat_set(a, 1, 0, 4.0);
    vt_mat_set(a, 1, 1, 5.0);
    vt_mat_set(a, 1, 2, 6.0);
    vt_mat_set(a, 2, 0, 7.0);
    vt_mat_set(a, 2, 1, 8.0);
    vt_mat_set(a, 2, 2, 10.0);
    CHECK_NEAR(vt_mat_det(a), -3.0, 1e-12);
    vt_mat_free(a);

    a = vt_mat_new(2, 2);
    vt_mat_set(a, 0, 0, 0.0);
    vt_mat_set(a, 0, 1, 2.0);
    vt_mat_set(a, 1, 0, 3.0);
    vt_mat_set(a, 1, 1, 0.0);
    CHECK_NEAR(vt_mat_det(a), -6.0, 1e-12);
    vt_mat_free(a);

    a = vt_mat_new(2, 2);
    vt_mat_set(a, 0, 0, 1.0);
    vt_mat_set(a, 0, 1, 2.0);
    vt_mat_set(a, 1, 0, 2.0);
    vt_mat_set(a, 1, 1, 4.0);
    CHECK_NEAR(vt_mat_det(a), 0.0, 1e-14);
    vt_mat_free(a);
}

static void test_complex_lu(void) {
    /* A = [[1+i, 2], [3, 1-i]] with x = [1, 1] gives b = [3+i, 4]. */
    vt_cmat *a = vt_cmat_new(2, 2);
    vt_cdx b[2], x[2];

    vt_cmat_set(a, 0, 0, 1.0, 1.0);
    vt_cmat_set(a, 0, 1, 2.0, 0.0);
    vt_cmat_set(a, 1, 0, 3.0, 0.0);
    vt_cmat_set(a, 1, 1, 1.0, -1.0);

    CHECK(vt_cmat_lu_factor(a) == 0);
    b[0].re = 3.0; b[0].im = 1.0;
    b[1].re = 4.0; b[1].im = -1.0;
    CHECK(vt_cmat_lu_solve(a, b, x) == 0);
    CHECK_NEAR(x[0].re, 1.0, 1e-12);
    CHECK_NEAR(x[0].im, 0.0, 1e-12);
    CHECK_NEAR(x[1].re, 1.0, 1e-12);
    CHECK_NEAR(x[1].im, 0.0, 1e-12);

    vt_cdx det = vt_cmat_det(a);
    CHECK_NEAR(det.re, -4.0, 1e-12);
    CHECK_NEAR(det.im, 0.0, 1e-12);
    vt_cmat_free(a);

    a = vt_cmat_new(2, 2);
    vt_cmat_set(a, 0, 0, 1.0, 0.0);
    vt_cmat_set(a, 0, 1, 2.0, 0.0);
    vt_cmat_set(a, 1, 0, 2.0, 0.0);
    vt_cmat_set(a, 1, 1, 4.0, 0.0);
    CHECK(vt_cmat_lu_factor(a) == -1);
    vt_cmat_free(a);
}

/* Bisection reference solver for scalar nonlinear device equations,
   independent of the Newton path inside the MNA engine. */
static double bisect(double (*f)(double), double lo, double hi, int iters) {
    for (int i = 0; i < iters; i++) {
        double mid = 0.5 * (lo + hi);
        if (f(mid) < 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return 0.5 * (lo + hi);
}

static double diode_f_1n4(double v) {
    return 1e-14 * (exp(v / VT_MNA_VT) - 1.0) - (5.0 - v) / 1000.0;
}

static double led_f(double v) {
    return 1e-19 * (exp(v / (2.0 * VT_MNA_VT)) - 1.0) - (5.0 - v) / 300.0;
}

static double nmos_f(double v) {
    /* level-1 triode: 0.1*(4v - v^2/2) = (5 - v)/1000 */
    return 0.1 * (4.0 * v - 0.5 * v * v) - (5.0 - v) / 1000.0;
}

static void test_rc_divider_dc(void) {
    vt_mna *s = vt_mna_new();
    int n_vcc = vt_mna_add_node(s, "VCC");
    int n_mid = vt_mna_add_node(s, "MID");
    vt_mna_elem e = {};
    double v[3];
    int iters = 0;

    e = {};
    e.kind = VT_MNA_VSRC;
    e.n_p = n_vcc;
    e.n_m = 0;
    e.val = 5.0;
    e.ac_mag = 1.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_R;
    e.n_p = n_vcc;
    e.n_m = n_mid;
    e.val = 10000.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_R;
    e.n_p = n_mid;
    e.n_m = 0;
    e.val = 20000.0;
    vt_mna_add_elem(s, &e);

    CHECK(vt_mna_dc_op(s, v, &iters) == 0);
    CHECK_NEAR(v[n_mid], 10.0 / 3.0, 1e-6);
    CHECK(iters <= 10);
    vt_mna_free(s);
}

static void test_rc_ac_cutoff(void) {
    vt_mna *s = vt_mna_new();
    int n_vcc = vt_mna_add_node(s, "VCC");
    int n_mid = vt_mna_add_node(s, "MID");
    vt_mna_elem e = {};
    double rth = 1.0 / (1.0 / 10000.0 + 1.0 / 20000.0);
    double fc = 1.0 / (2.0 * 3.14159265358979323846 * rth * 1e-7);
    int npts = 61;
    double *freqs = (double *)malloc(sizeof(double) * (size_t)npts);
    double *mag = (double *)malloc(sizeof(double) * (size_t)npts * 3);
    double *pha = (double *)malloc(sizeof(double) * (size_t)npts * 3);

    e = {};
    e.kind = VT_MNA_VSRC;
    e.n_p = n_vcc;
    e.n_m = 0;
    e.val = 5.0;
    e.ac_mag = 1.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_R;
    e.n_p = n_vcc;
    e.n_m = n_mid;
    e.val = 10000.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_R;
    e.n_p = n_mid;
    e.n_m = 0;
    e.val = 20000.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_C;
    e.n_p = n_mid;
    e.n_m = 0;
    e.val = 1e-7;
    vt_mna_add_elem(s, &e);

    /* passband gain 2/3 at 1 Hz */
    CHECK(vt_mna_ac_sweep(s, 1.0, fc, 1, freqs, mag, pha) == 0);
    CHECK_NEAR(mag[2], 20.0 * log10(2.0 / 3.0), 0.02);

    /* -3 dB point and -45 deg phase at fc */
    CHECK(vt_mna_ac_sweep(s, fc, fc, 1, freqs, mag, pha) == 0);
    CHECK_NEAR(mag[2], 20.0 * log10(2.0 / 3.0) - 3.0103, 0.02);
    CHECK_NEAR(pha[2], -45.0, 0.5);

    /* one decade past fc: |H| ~ (2/3)*(fc/f) */
    CHECK(vt_mna_ac_sweep(s, 10.0 * fc, 10.0 * fc, 1, freqs, mag, pha) == 0);
    CHECK_NEAR(mag[2], 20.0 * log10((2.0 / 3.0) / 10.05), 0.05);

    /* full log sweep stays monotonic decreasing above fc */
    CHECK(vt_mna_ac_sweep(s, 1.0, 1e6, npts, freqs, mag, pha) == 0);
    {
        int i_at_fc = 0;
        double best = 1e300;
        for (int i = 0; i < npts; i++) {
            double d = fabs(freqs[i] - fc);
            if (d < best) {
                best = d;
                i_at_fc = i;
            }
        }
        for (int i = i_at_fc + 1; i < npts; i++) {
            CHECK(mag[(size_t)i * 3 + 2] < mag[(size_t)(i - 1) * 3 + 2]);
        }
    }
    free(freqs);
    free(mag);
    free(pha);
    vt_mna_free(s);
}

static void test_diode_newton(void) {
    vt_mna *s = vt_mna_new();
    int n_v = vt_mna_add_node(s, "V");
    int n_d = vt_mna_add_node(s, "D");
    vt_mna_elem e = {};
    double v[3];
    int iters = 0;
    double v_ref;

    e = {};
    e.kind = VT_MNA_VSRC;
    e.n_p = n_v;
    e.n_m = 0;
    e.val = 5.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_R;
    e.n_p = n_v;
    e.n_m = n_d;
    e.val = 1000.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_DIODE;
    e.n_p = n_d;
    e.n_m = 0;
    e.isat = 1e-14;
    e.n_exp = 1.0;
    vt_mna_add_elem(s, &e);

    CHECK(vt_mna_dc_op(s, v, &iters) == 0);
    v_ref = bisect(diode_f_1n4, 0.0, 1.0, 200);
    CHECK_NEAR(v[n_d], v_ref, 1e-6);
    /* independent residual check of the exponential law */
    CHECK(fabs(1e-14 * (exp(v[n_d] / VT_MNA_VT) - 1.0) - (5.0 - v[n_d]) / 1000.0) < 1e-9);
    vt_mna_free(s);
}

static void test_led_newton(void) {
    vt_mna *s = vt_mna_new();
    int n_v = vt_mna_add_node(s, "V");
    int n_d = vt_mna_add_node(s, "D");
    vt_mna_elem e = {};
    double v[3];
    int iters = 0;
    double v_ref;

    e = {};
    e.kind = VT_MNA_VSRC;
    e.n_p = n_v;
    e.n_m = 0;
    e.val = 5.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_R;
    e.n_p = n_v;
    e.n_m = n_d;
    e.val = 300.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_LED;
    e.n_p = n_d;
    e.n_m = 0;
    e.isat = 1e-19;
    e.n_exp = 2.0;
    vt_mna_add_elem(s, &e);

    CHECK(vt_mna_dc_op(s, v, &iters) == 0);
    v_ref = bisect(led_f, 0.0, 3.0, 200);
    CHECK_NEAR(v[n_d], v_ref, 1e-6);
    CHECK(fabs(1e-19 * (exp(v[n_d] / (2.0 * VT_MNA_VT)) - 1.0) - (5.0 - v[n_d]) / 300.0) < 1e-9);
    vt_mna_free(s);
}

static void test_nmos_switch(void) {
    vt_mna *s = vt_mna_new();
    int n_vdd = vt_mna_add_node(s, "VDD");
    int n_d = vt_mna_add_node(s, "D");
    int n_g = vt_mna_add_node(s, "G");
    vt_mna_elem e = {};
    double v[4];
    int iters = 0;
    double v_ref;

    e = {};
    e.kind = VT_MNA_VSRC;
    e.n_p = n_vdd;
    e.n_m = 0;
    e.val = 5.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_VSRC;
    e.n_p = n_g;
    e.n_m = 0;
    e.val = 5.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_R;
    e.n_p = n_vdd;
    e.n_m = n_d;
    e.val = 1000.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_NMOS;
    e.n_p = n_d;
    e.n_m = 0;
    e.n_g = n_g;
    e.kn = 0.1;
    e.vth = 1.0;
    vt_mna_add_elem(s, &e);

    CHECK(vt_mna_dc_op(s, v, &iters) == 0);
    v_ref = bisect(nmos_f, 0.0, 0.1, 200);
    CHECK_NEAR(v[n_d], v_ref, 1e-6);
    CHECK(fabs(0.1 * (4.0 * v[n_d] - 0.5 * v[n_d] * v[n_d]) - (5.0 - v[n_d]) / 1000.0) < 1e-9);
    vt_mna_free(s);
}

static void test_ldo_regulator(void) {
    vt_mna *s = vt_mna_new();
    int n_in = vt_mna_add_node(s, "IN");
    int n_out = vt_mna_add_node(s, "OUT");
    vt_mna_elem e = {};
    double v[3];
    int iters = 0;

    e = {};
    e.kind = VT_MNA_VSRC;
    e.n_p = n_in;
    e.n_m = 0;
    e.val = 5.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_LDO;
    e.n_p = n_out;
    e.n_m = 0;
    e.n_g = n_in;
    e.vset = 3.3;
    e.ron = 1.0;
    e.iq = 0.001;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_R;
    e.n_p = n_out;
    e.n_m = 0;
    e.val = 330.0;
    vt_mna_add_elem(s, &e);

    CHECK(vt_mna_dc_op(s, v, &iters) == 0);
    CHECK_NEAR(v[n_out], 3.3, 1e-6);
    vt_mna_free(s);
}

static void test_rc_transient(void) {
    vt_mna *s = vt_mna_new();
    int n_src = vt_mna_add_node(s, "SRC");
    int n_mid = vt_mna_add_node(s, "MID");
    vt_mna_elem e = {};
    int nsteps = 500;
    double *t_arr = (double *)malloc(sizeof(double) * (size_t)(nsteps + 1));
    double *v_arr = (double *)malloc(sizeof(double) * (size_t)(nsteps + 1) * 3);
    int ns;

    e = {};
    e.kind = VT_MNA_VSRC;
    e.n_p = n_src;
    e.n_m = 0;
    e.val = 5.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_R;
    e.n_p = n_src;
    e.n_m = n_mid;
    e.val = 1000.0;
    vt_mna_add_elem(s, &e);

    e = {};
    e.kind = VT_MNA_C;
    e.n_p = n_mid;
    e.n_m = 0;
    e.val = 1e-6;
    e.v0 = 0.0;
    vt_mna_add_elem(s, &e);

    ns = vt_mna_transient(s, 0.0, 5e-3, 1e-5, t_arr, v_arr);
    CHECK(ns == nsteps);
    /* initial condition honored at t0 */
    CHECK_NEAR(v_arr[n_mid], 0.0, 1e-9);
    /* trapezoidal charge curve vs analytic 5*(1-exp(-t/RC)) */
    {
        int checks[] = {100, 200, 300, 400, 500};
        for (int k = 0; k < 5; k++) {
            int idx = checks[k];
            double t = t_arr[idx];
            double v_exact = 5.0 * (1.0 - exp(-t / 1e-3));
            CHECK_NEAR(v_arr[(size_t)idx * 3 + n_mid], v_exact, 0.05);
        }
    }
    CHECK_NEAR(t_arr[nsteps], 5e-3, 1e-12);
    free(t_arr);
    free(v_arr);
    vt_mna_free(s);
}

static void test_thermal_diffusion(void) {
    vt_thermal *th = vt_thermal_new(21, 21, 1e-3);
    int iters = 0;
    double t1_center, t1_edge, t1_corner, t1_diag;
    double tc2;

    CHECK(th != NULL);
    CHECK(vt_thermal_set_env(th, 1.0, 10.0, 25.0, 1.6e-3) == 0);
    CHECK(vt_thermal_add_power(th, 10, 10, 1.0) == 0);
    CHECK(vt_thermal_solve(th, 1e-6, 100000, &iters) == 0);
    CHECK(iters > 0);

    t1_center = vt_thermal_temp(th, 10, 10);
    t1_edge = vt_thermal_temp(th, 10, 0);
    t1_corner = vt_thermal_temp(th, 0, 0);
    t1_diag = vt_thermal_temp(th, 13, 7);

    /* heat spreads outward and cools toward the convective boundary */
    CHECK(t1_center > t1_edge);
    CHECK(t1_edge > t1_corner);
    CHECK(t1_center > 25.0);
    CHECK(vt_thermal_temp(th, 11, 10) < t1_center);
    CHECK(vt_thermal_temp(th, 12, 10) < vt_thermal_temp(th, 11, 10));

    /* symmetric source on a symmetric grid: diagonal symmetry */
    CHECK_NEAR(t1_diag, vt_thermal_temp(th, 7, 13), 1e-3);

    /* the hottest cell is the injected one */
    {
        int mx = -1, my = -1;
        double tmax = vt_thermal_max(th, &mx, &my);
        CHECK_NEAR(tmax, t1_center, 1e-12);
        CHECK(mx == 10 && my == 10);
    }
    vt_thermal_free(th);

    /* linearity: doubling the power doubles the rise above ambient */
    th = vt_thermal_new(21, 21, 1e-3);
    CHECK(vt_thermal_set_env(th, 1.0, 10.0, 25.0, 1.6e-3) == 0);
    CHECK(vt_thermal_add_power(th, 10, 10, 2.0) == 0);
    CHECK(vt_thermal_solve(th, 1e-6, 100000, &iters) == 0);
    tc2 = vt_thermal_temp(th, 10, 10);
    CHECK_NEAR(tc2 - 25.0, 2.0 * (t1_center - 25.0), 1e-3);
    vt_thermal_free(th);

    /* no sources: the field stays at ambient */
    th = vt_thermal_new(21, 21, 1e-3);
    CHECK(vt_thermal_set_env(th, 1.0, 10.0, 25.0, 1.6e-3) == 0);
    CHECK(vt_thermal_solve(th, 1e-6, 100, &iters) == 0);
    CHECK_NEAR(vt_thermal_temp(th, 5, 5), 25.0, 1e-12);
    vt_thermal_free(th);
}

static void test_si_microstrip(void) {
    double u = 0.0, w, z_lo, z_hi;
    double db_near, db_far, db_long;

    /* Hammerstad-Jensen limits: er_eff approaches er for wide strips
       and grows monotonically with u */
    CHECK(vt_si_er_eff(1000.0, 4.5) > 4.4);
    CHECK(vt_si_er_eff(1000.0, 4.5) <= 4.5);
    CHECK(vt_si_er_eff(1.0, 4.5) < vt_si_er_eff(2.0, 4.5));
    CHECK(vt_si_er_eff(2.0, 4.5) < vt_si_er_eff(10.0, 4.5));

    /* 50 ohm on an FR4-like stackup, round-tripped through the
       inverse width solver */
    w = vt_si_width_for_z0(50.0, 1.6e-3, 4.5, &u);
    CHECK(w > 2.5e-3 && w < 3.5e-3);
    CHECK_NEAR(u * 1.6e-3, w, 1e-12);
    CHECK_NEAR(vt_si_z0(w, 1.6e-3, 4.5), 50.0, 0.05);

    /* Z0 falls monotonically with width */
    CHECK(vt_si_z0(1e-3, 1.6e-3, 4.5) > vt_si_z0(2e-3, 1.6e-3, 4.5));
    CHECK(vt_si_z0(2e-3, 1.6e-3, 4.5) > vt_si_z0(3e-3, 1.6e-3, 4.5));

    /* narrow/wide branches stay continuous across u = 1 */
    z_lo = vt_si_z0(0.999e-3, 1e-3, 4.5);
    z_hi = vt_si_z0(1.001e-3, 1e-3, 4.5);
    CHECK(fabs(z_lo - z_hi) / z_lo < 0.015);

    /* propagation delay */
    CHECK_NEAR(vt_si_delay_per_m(4.5), sqrt(4.5) / 299792458.0, 1e-15);

    /* crosstalk: tighter spacing couples more, longer runs couple more */
    db_near = vt_si_crosstalk_next_db(0.25e-3, 0.2e-3, 1.6e-3, 4.5,
                                      20e-3, 1e-9);
    db_far = vt_si_crosstalk_next_db(0.25e-3, 2.0e-3, 1.6e-3, 4.5,
                                     20e-3, 1e-9);
    db_long = vt_si_crosstalk_next_db(0.25e-3, 0.2e-3, 1.6e-3, 4.5,
                                      80e-3, 1e-9);
    CHECK(db_near < 0.0);
    CHECK(db_near > db_far);
    CHECK(db_long >= db_near);
}

int main(void) {
    test_real_lu_solve();
    test_partial_pivoting();
    test_singular_detection();
    test_determinant();
    test_complex_lu();
    test_rc_divider_dc();
    test_rc_ac_cutoff();
    test_diode_newton();
    test_led_newton();
    test_nmos_switch();
    test_ldo_regulator();
    test_rc_transient();
    test_thermal_diffusion();
    test_si_microstrip();

    if (g_failures != 0) {
        std::printf("mna math tests: %d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("mna math tests: all passed\n");
    return 0;
}