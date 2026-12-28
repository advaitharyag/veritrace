#ifndef VT_SI_MATH_H
#define VT_SI_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

/* Hammerstad-Jensen microstrip model and parallel-trace crosstalk
   estimate. Lengths are meters, impedances ohms, crosstalk dB. */

/* Effective permittivity of a microstrip of width w over a ground
   plane at height h in dielectric er, as u = w/h. */
double vt_si_er_eff(double u, double er);

/* Characteristic impedance of that microstrip. Returns -1.0 for
   invalid geometry. */
double vt_si_z0(double w, double h, double er);

/* Strip width [m] giving z0_target [ohm]; u = w/h is written to
   u_out when provided. Returns -1.0 when the target is unreachable
   for the search range. */
double vt_si_width_for_z0(double z0_target, double h, double er, double *u_out);

/* One-way propagation delay [s/m] for a given effective permittivity. */
double vt_si_delay_per_m(double er_eff);

/* Near-end crosstalk estimate [dB relative to the aggressor] for two
   parallel microstrips of width w with edge gap s over height h in
   dielectric er, running parallel for length_m with signal rise time
   tr_s. Returns 0.0 dB when the inputs do not define a coupling path. */
double vt_si_crosstalk_next_db(double w, double s, double h, double er,
                               double length_m, double tr_s);

#ifdef __cplusplus
}
#endif

#endif /* VT_SI_MATH_H */