#ifndef VT_MNA_H
#define VT_MNA_H

#ifdef __cplusplus
extern "C" {
#endif

/* Thermal voltage kT/q at 300 K for the diode and LED models. */
#define VT_MNA_VT 0.025853

/* Element kinds handled by the MNA engine. */
enum {
    VT_MNA_R = 1,   /* linear resistor */
    VT_MNA_VSRC,    /* independent voltage source (MNA branch current) */
    VT_MNA_ISRC,    /* independent current source */
    VT_MNA_C,       /* linear capacitor (transient companion model) */
    VT_MNA_L,       /* linear inductor (transient companion model) */
    VT_MNA_DIODE,   /* exponential diode, damped Newton-Raphson */
    VT_MNA_LED,     /* LED: diode model with its own isat/n_exp */
    VT_MNA_NMOS,    /* level-1 NMOS switch, damped Newton-Raphson */
    VT_MNA_LDO      /* behavioral LDO regulator */
};

typedef struct vt_mna_elem {
    int kind;
    int n_p;        /* positive node index, 0 = ground */
    int n_m;        /* negative node index, 0 = ground */
    int n_g;        /* gate/control node (NMOS, LDO sense), 0 if unused */
    double val;     /* R [ohm], VSRC/ISRC [V/A], C [F], L [H] */
    double ac_mag;  /* AC small-signal magnitude of VSRC/ISRC */
    double ac_phase;/* AC phase [rad] */
    double isat;    /* diode/LED saturation current [A] */
    double n_exp;   /* diode/LED emission coefficient */
    double rs;      /* diode/LED series resistance [ohm] */
    double vth;     /* NMOS threshold [V] */
    double kn;      /* NMOS transconductance parameter [A/V^2] */
    double lambda;  /* NMOS channel-length modulation [1/V] */
    double vset;    /* LDO output setpoint [V] */
    double ron;     /* LDO output resistance [ohm] */
    double iq;      /* LDO input quiescent current [A] */
    double v0;      /* capacitor initial voltage [V] at t0 */
    double i0;      /* inductor initial current [A] at t0 */
} vt_mna_elem;

typedef struct vt_mna vt_mna;

vt_mna *vt_mna_new(void);
void vt_mna_free(vt_mna *s);

/* Appends a node and returns its index, or -1 on failure. Node 0 is
   ground. A duplicate name returns the existing index. */
int vt_mna_add_node(vt_mna *s, const char *name);
int vt_mna_node_count(const vt_mna *s);
const char *vt_mna_node_name(const vt_mna *s, int idx);

/* Appends an element and returns its index, or -1 on invalid input.
   Node indices must already exist (0 = ground). */
int vt_mna_add_elem(vt_mna *s, const vt_mna_elem *e);
int vt_mna_elem_count(const vt_mna *s);

/* Updates val of an existing element (used to drive time-varying
   sources between transient steps). Returns 0 or -1. */
int vt_mna_set_elem_val(vt_mna *s, int idx, double val);

/* Element by index, or NULL when idx is out of range. */
const vt_mna_elem *vt_mna_elem_at(const vt_mna *s, int idx);

/* Sets the AC small-signal phasor of a VSRC or ISRC element. */
int vt_mna_set_elem_ac(vt_mna *s, int idx, double mag, double phase_rad);

/* Evaluates the terminal current [A] of element idx flowing from n_p
   through the element to n_m at the node voltage vector v (node_count
   entries, index 0 = ground). Covers R, C, L (DC: zero), DIODE, LED and
   NMOS (drain current). Returns -1 for elements whose current lives in
   the branch-current unknowns (VSRC, LDO) or for invalid input. */
int vt_mna_elem_current(const vt_mna *s, int idx, const double *v,
                        double *i_out);

/* Per-step callback invoked before each transient step stamps the system.
   Co-simulation uses it to update time-varying Thevenin source values. */
typedef void (*vt_mna_step_fn)(void *user_data, int step, double t);
void vt_mna_set_step_hook(vt_mna *s, vt_mna_step_fn fn, void *user_data);

/* DC operating point via damped Newton-Raphson. A Gmin = 1e-12 S shunt
   conductance keeps floating nodes solvable. v_out holds node_count
   voltages (index 0 = ground). Returns 0 when the max KCL residual is
   below 1e-9 A, -1 on failure. iters receives the iteration count. */
int vt_mna_dc_op(vt_mna *s, double *v_out, int *iters);

/* AC small-signal sweep around the stored DC operating point (or a fresh
   DC solve when none is stored) over log-spaced frequencies from f0 to
   f1. Devices are linearized at the OP; the LDO is its output resistance
   and supplies no branch unknown. VSRC and ISRC elements carry the AC
   phasor set by vt_mna_set_elem_ac. freqs has n_points entries; mag_db
   and phase_deg have
   n_points * node_count entries, row-major by frequency then node.
   Returns 0 or -1. */
int vt_mna_ac_sweep(vt_mna *s, double f0, double f1, int n_points,
                    double *freqs, double *mag_db, double *phase_deg);

/* Transient analysis with trapezoidal companion models for C and L and
   Newton-Raphson for nonlinear devices at every step. The first time
   point applies element initial conditions v0/i0; when those conflict
   with the rest of the network (for example a capacitor at v0 across an
   ideal source) the DC operating point is used as the initial state
   instead, so the circuit starts in steady state. t_arr holds n_steps+1
   entries; v_arr holds (n_steps+1) * node_count entries, row-major by
   time then node. Returns the step count, or -1 on failure. */
int vt_mna_transient(vt_mna *s, double t0, double t1, double dt,
                     double *t_arr, double *v_arr);

#ifdef __cplusplus
}
#endif

#endif /* VT_MNA_H */