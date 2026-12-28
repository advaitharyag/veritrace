#include "si_math.h"

#include <math.h>

#define VT_PI 3.14159265358979323846
#define VT_C0 299792458.0
#define VT_MU0 1.2566370614359173e-6

/* Hammerstad-Jensen quasi-TEM effective permittivity. For u >= 1 the
   wide-strip branch applies; below u = 1 the (1-u)^4 term accounts
   for field crowding under the narrow strip. er_eff -> er as u -> inf. */
double vt_si_er_eff(double u, double er) {
    double base, corr;

    if (u < 1e-6) {
        u = 1e-6;
    }
    if (er < 1.0) {
        er = 1.0;
    }
    base = (er + 1.0) / 2.0 +
           (er - 1.0) / 2.0 * pow(1.0 + 12.0 / u, -0.5);
    if (u < 1.0) {
        double d = 1.0 - u;
        corr = 0.04 * d * d * d * d;
    } else {
        corr = 0.0;
    }
    return base + corr;
}

/* Hammerstad-Jensen characteristic impedance. The narrow-strip and
   wide-strip branches agree within about 0.5% at u = 1. */
double vt_si_z0(double w, double h, double er) {
    double u, e, se;

    if (!(w > 0.0) || !(h > 0.0)) {
        return -1.0;
    }
    u = w / h;
    e = vt_si_er_eff(u, er);
    se = sqrt(e);
    if (u < 1.0) {
        return (60.0 / se) * log(8.0 / u + u / 4.0);
    }
    return 120.0 * VT_PI / (se * (u + 1.393 + 0.667 * log(u + 1.444)));
}

/* Z0 falls monotonically with u, so the target width is found by
   bisection on u in [1e-4, 1e3]. */
double vt_si_width_for_z0(double z0_target, double h, double er, double *u_out) {
    double lo = 1e-4, hi = 1e3, mid, z;
    int i;

    if (!(z0_target > 0.0) || !(h > 0.0)) {
        return -1.0;
    }
    if (vt_si_z0(lo * h, h, er) < z0_target ||
        vt_si_z0(hi * h, h, er) > z0_target) {
        return -1.0;
    }
    for (i = 0; i < 100; i++) {
        mid = 0.5 * (lo + hi);
        z = vt_si_z0(mid * h, h, er);
        if (z > z0_target) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    mid = 0.5 * (lo + hi);
    if (u_out) {
        *u_out = mid;
    }
    return mid * h;
}

double vt_si_delay_per_m(double er_eff) {
    if (!(er_eff > 0.0)) {
        return 0.0;
    }
    return sqrt(er_eff) / VT_C0;
}

/* Weak-coupling near-end estimate. The mutual partial inductance of
   two parallel conductors at height h above their image is
   Lm = (mu0/2pi) ln(D'/D) with D the center spacing and D' the
   conductor-to-image distance; the traces are approximated as round
   wires of radius w/2. For a quasi-TEM pair kL = kC, so the ramp
   response amplitude is k * min(2*TD/Tr, 1) times the aggressor. */
double vt_si_crosstalk_next_db(double w, double s, double h, double er,
                               double length_m, double tr_s) {
    double u, e, z0, l0, d, d_img, lm, kl, v, td, amp;

    if (!(w > 0.0) || s < 0.0 || !(h > 0.0) || !(length_m > 0.0) ||
        !(tr_s > 0.0)) {
        return 0.0;
    }
    u = w / h;
    e = vt_si_er_eff(u, er);
    z0 = vt_si_z0(w, h, er);
    if (z0 <= 0.0) {
        return 0.0;
    }
    l0 = z0 * sqrt(e) / VT_C0;
    d = w + s;
    d_img = sqrt(d * d + 4.0 * h * h);
    lm = (VT_MU0 / (2.0 * VT_PI)) * log(d_img / d);
    kl = lm / l0;
    v = VT_C0 / sqrt(e);
    td = length_m / v;
    amp = kl * (2.0 * td / tr_s < 1.0 ? 2.0 * td / tr_s : 1.0);
    if (amp <= 0.0) {
        return 0.0;
    }
    return 20.0 * log10(amp);
}