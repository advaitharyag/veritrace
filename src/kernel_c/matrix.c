#include "matrix.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* A pivot below this fraction of the initial matrix scale is treated as
   numerically singular; double precision carries ~15 decimal digits. */
#define VT_MAT_PIVOT_TOL 1e-14

vt_mat *vt_mat_new(int rows, int cols) {
    vt_mat *m;
    int i;

    if (rows <= 0 || cols <= 0) {
        return NULL;
    }
    m = (vt_mat *)calloc(1, sizeof(vt_mat));
    if (!m) {
        return NULL;
    }
    m->rows = rows;
    m->cols = cols;
    m->data = (double *)calloc((size_t)rows * (size_t)cols, sizeof(double));
    m->piv = (int *)calloc((size_t)rows, sizeof(int));
    if (!m->data || !m->piv) {
        free(m->data);
        free(m->piv);
        free(m);
        return NULL;
    }
    for (i = 0; i < rows; i++) {
        m->piv[i] = i;
    }
    return m;
}

void vt_mat_free(vt_mat *m) {
    if (!m) {
        return;
    }
    free(m->data);
    free(m->piv);
    free(m);
}

void vt_mat_zero(vt_mat *m) {
    if (m && m->data) {
        memset(m->data, 0, (size_t)m->rows * (size_t)m->cols * sizeof(double));
        m->factored = 0;
    }
}

int vt_mat_set(vt_mat *m, int r, int c, double v) {
    if (!m || r < 0 || r >= m->rows || c < 0 || c >= m->cols) {
        return -1;
    }
    m->data[r * m->cols + c] = v;
    m->factored = 0;
    return 0;
}

double vt_mat_get(const vt_mat *m, int r, int c) {
    if (!m || r < 0 || r >= m->rows || c < 0 || c >= m->cols) {
        return 0.0;
    }
    return m->data[r * m->cols + c];
}

void vt_mat_add(vt_mat *m, int r, int c, double v) {
    if (!m || r < 0 || r >= m->rows || c < 0 || c >= m->cols) {
        return;
    }
    m->data[r * m->cols + c] += v;
    m->factored = 0;
}

int vt_mat_lu_factor(vt_mat *m) {
    int n, i, j, k, p;
    double scale = 0.0, mx, tol, aii;

    if (!m || m->cols != m->rows) {
        return -1;
    }
    n = m->rows;

    for (i = 0; i < n; i++) {
        for (j = 0; j < n; j++) {
            double a = fabs(m->data[i * n + j]);
            if (a > scale) {
                scale = a;
            }
        }
    }
    if (scale == 0.0) {
        m->factored = 0;
        return -1;
    }
    tol = VT_MAT_PIVOT_TOL * scale;

    m->det_sign = 1;
    for (k = 0; k < n - 1; k++) {
        p = k;
        mx = fabs(m->data[k * n + k]);
        for (i = k + 1; i < n; i++) {
            double a = fabs(m->data[i * n + k]);
            if (a > mx) {
                mx = a;
                p = i;
            }
        }
        if (mx < tol) {
            m->factored = 0;
            return -1;
        }
        m->piv[k] = p;
        if (p != k) {
            for (j = 0; j < n; j++) {
                double t = m->data[k * n + j];
                m->data[k * n + j] = m->data[p * n + j];
                m->data[p * n + j] = t;
            }
            m->det_sign = -m->det_sign;
        }
        aii = m->data[k * n + k];
        for (i = k + 1; i < n; i++) {
            double mik = m->data[i * n + k] / aii;
            m->data[i * n + k] = mik;
            for (j = k + 1; j < n; j++) {
                m->data[i * n + j] -= mik * m->data[k * n + j];
            }
        }
    }
    if (fabs(m->data[(n - 1) * n + n - 1]) < tol) {
        m->factored = 0;
        return -1;
    }
    m->factored = 1;
    return 0;
}

int vt_mat_lu_solve(const vt_mat *m, const double *b, double *x) {
    int n, i, j, p;

    if (!m || !m->factored || !b || !x) {
        return -1;
    }
    n = m->rows;
    for (i = 0; i < n; i++) {
        x[i] = b[i];
    }
    /* Replay the recorded row swaps onto the right-hand side. */
    for (i = 0; i < n; i++) {
        p = m->piv[i];
        if (p != i) {
            double t = x[i];
            x[i] = x[p];
            x[p] = t;
        }
    }
    /* Forward substitution through the unit-diagonal L block. */
    for (i = 1; i < n; i++) {
        double s = x[i];
        for (j = 0; j < i; j++) {
            s -= m->data[i * n + j] * x[j];
        }
        x[i] = s;
    }
    /* Back substitution through U. */
    for (i = n - 1; i >= 0; i--) {
        double s = x[i];
        for (j = i + 1; j < n; j++) {
            s -= m->data[i * n + j] * x[j];
        }
        x[i] = s / m->data[i * n + i];
    }
    return 0;
}

double vt_mat_det(const vt_mat *m) {
    vt_mat *c;
    double det, sign;
    int i;

    if (!m) {
        return 0.0;
    }
    /* If the caller already factored, data holds packed L|U and the
       determinant is the signed product of the U diagonal. */
    if (m->factored) {
        det = 1.0;
        for (i = 0; i < m->rows; i++) {
            det *= m->data[i * m->rows + i];
        }
        return (m->det_sign < 0) ? -det : det;
    }
    c = vt_mat_new(m->rows, m->cols);
    if (!c) {
        return 0.0;
    }
    memcpy(c->data, m->data, (size_t)m->rows * (size_t)m->cols * sizeof(double));
    if (vt_mat_lu_factor(c) != 0) {
        vt_mat_free(c);
        return 0.0;
    }
    det = 1.0;
    for (i = 0; i < c->rows; i++) {
        det *= c->data[i * c->rows + i];
    }
    sign = (c->det_sign < 0) ? -1.0 : 1.0;
    vt_mat_free(c);
    return sign * det;
}

vt_cmat *vt_cmat_new(int rows, int cols) {
    vt_cmat *m;
    int i;

    if (rows <= 0 || cols <= 0) {
        return NULL;
    }
    m = (vt_cmat *)calloc(1, sizeof(vt_cmat));
    if (!m) {
        return NULL;
    }
    m->rows = rows;
    m->cols = cols;
    m->re = (double *)calloc((size_t)rows * (size_t)cols, sizeof(double));
    m->im = (double *)calloc((size_t)rows * (size_t)cols, sizeof(double));
    m->piv = (int *)calloc((size_t)rows, sizeof(int));
    if (!m->re || !m->im || !m->piv) {
        free(m->re);
        free(m->im);
        free(m->piv);
        free(m);
        return NULL;
    }
    for (i = 0; i < rows; i++) {
        m->piv[i] = i;
    }
    return m;
}

void vt_cmat_free(vt_cmat *m) {
    if (!m) {
        return;
    }
    free(m->re);
    free(m->im);
    free(m->piv);
    free(m);
}

void vt_cmat_zero(vt_cmat *m) {
    if (m && m->re && m->im) {
        size_t n = (size_t)m->rows * (size_t)m->cols;
        memset(m->re, 0, n * sizeof(double));
        memset(m->im, 0, n * sizeof(double));
        m->factored = 0;
    }
}

void vt_cmat_set(vt_cmat *m, int r, int c, double re, double im) {
    if (!m || r < 0 || r >= m->rows || c < 0 || c >= m->cols) {
        return;
    }
    m->re[r * m->cols + c] = re;
    m->im[r * m->cols + c] = im;
    m->factored = 0;
}

void vt_cmat_get(const vt_cmat *m, int r, int c, double *re, double *im) {
    if (!m || r < 0 || r >= m->rows || c < 0 || c >= m->cols) {
        if (re) *re = 0.0;
        if (im) *im = 0.0;
        return;
    }
    if (re) *re = m->re[r * m->cols + c];
    if (im) *im = m->im[r * m->cols + c];
}

void vt_cmat_add(vt_cmat *m, int r, int c, double re, double im) {
    if (!m || r < 0 || r >= m->rows || c < 0 || c >= m->cols) {
        return;
    }
    m->re[r * m->cols + c] += re;
    m->im[r * m->cols + c] += im;
    m->factored = 0;
}

int vt_cmat_lu_factor(vt_cmat *m) {
    int n, i, j, k, p;
    double scale = 0.0, mx, tol;

    if (!m || m->cols != m->rows) {
        return -1;
    }
    n = m->rows;

    for (i = 0; i < n; i++) {
        for (j = 0; j < n; j++) {
            double a = hypot(m->re[i * n + j], m->im[i * n + j]);
            if (a > scale) {
                scale = a;
            }
        }
    }
    if (scale == 0.0) {
        m->factored = 0;
        return -1;
    }
    tol = VT_MAT_PIVOT_TOL * scale;

    m->det_sign = 1;
    for (k = 0; k < n - 1; k++) {
        p = k;
        mx = hypot(m->re[k * n + k], m->im[k * n + k]);
        for (i = k + 1; i < n; i++) {
            double a = hypot(m->re[i * n + k], m->im[i * n + k]);
            if (a > mx) {
                mx = a;
                p = i;
            }
        }
        if (mx < tol) {
            m->factored = 0;
            return -1;
        }
        m->piv[k] = p;
        if (p != k) {
            for (j = 0; j < n; j++) {
                double tr = m->re[k * n + j];
                double ti = m->im[k * n + j];
                m->re[k * n + j] = m->re[p * n + j];
                m->im[k * n + j] = m->im[p * n + j];
                m->re[p * n + j] = tr;
                m->im[p * n + j] = ti;
            }
            m->det_sign = -m->det_sign;
        }
        {
            double ar = m->re[k * n + k];
            double ai = m->im[k * n + k];
            double den = ar * ar + ai * ai;
            for (i = k + 1; i < n; i++) {
                double br = m->re[i * n + k];
                double bi = m->im[i * n + k];
                double mik_r = (br * ar + bi * ai) / den;
                double mik_i = (bi * ar - br * ai) / den;
                m->re[i * n + k] = mik_r;
                m->im[i * n + k] = mik_i;
                for (j = k + 1; j < n; j++) {
                    double kr = m->re[k * n + j];
                    double ki = m->im[k * n + j];
                    m->re[i * n + j] -= mik_r * kr - mik_i * ki;
                    m->im[i * n + j] -= mik_r * ki + mik_i * kr;
                }
            }
        }
    }
    if (hypot(m->re[(n - 1) * n + n - 1], m->im[(n - 1) * n + n - 1]) < tol) {
        m->factored = 0;
        return -1;
    }
    m->factored = 1;
    return 0;
}

int vt_cmat_lu_solve(const vt_cmat *m, const vt_cdx *b, vt_cdx *x) {
    int n, i, j, p;

    if (!m || !m->factored || !b || !x) {
        return -1;
    }
    n = m->rows;
    for (i = 0; i < n; i++) {
        x[i].re = b[i].re;
        x[i].im = b[i].im;
    }
    for (i = 0; i < n; i++) {
        p = m->piv[i];
        if (p != i) {
            vt_cdx t = x[i];
            x[i] = x[p];
            x[p] = t;
        }
    }
    for (i = 1; i < n; i++) {
        double sr = x[i].re;
        double si = x[i].im;
        for (j = 0; j < i; j++) {
            double lr = m->re[i * n + j];
            double li = m->im[i * n + j];
            sr -= lr * x[j].re - li * x[j].im;
            si -= lr * x[j].im + li * x[j].re;
        }
        x[i].re = sr;
        x[i].im = si;
    }
    for (i = n - 1; i >= 0; i--) {
        double sr = x[i].re;
        double si = x[i].im;
        for (j = i + 1; j < n; j++) {
            double ur = m->re[i * n + j];
            double ui = m->im[i * n + j];
            sr -= ur * x[j].re - ui * x[j].im;
            si -= ur * x[j].im + ui * x[j].re;
        }
        {
            double dr = m->re[i * n + i];
            double di = m->im[i * n + i];
            double den = dr * dr + di * di;
            x[i].re = (sr * dr + si * di) / den;
            x[i].im = (si * dr - sr * di) / den;
        }
    }
    return 0;
}

vt_cdx vt_cmat_det(const vt_cmat *m) {
    vt_cmat *c;
    vt_cdx det;
    int i;

    det.re = 1.0;
    det.im = 0.0;
    if (!m) {
        det.re = 0.0;
        return det;
    }
    /* Factored matrices store packed L|U: signed product of U diagonal. */
    if (m->factored) {
        for (i = 0; i < m->rows; i++) {
            double dr = m->re[i * m->rows + i];
            double di = m->im[i * m->rows + i];
            double nr = det.re * dr - det.im * di;
            double ni = det.re * di + det.im * dr;
            det.re = nr;
            det.im = ni;
        }
        if (m->det_sign < 0) {
            det.re = -det.re;
            det.im = -det.im;
        }
        return det;
    }
    c = vt_cmat_new(m->rows, m->cols);
    if (!c) {
        det.re = 0.0;
        det.im = 0.0;
        return det;
    }
    memcpy(c->re, m->re, (size_t)m->rows * (size_t)m->cols * sizeof(double));
    memcpy(c->im, m->im, (size_t)m->rows * (size_t)m->cols * sizeof(double));
    if (vt_cmat_lu_factor(c) != 0) {
        vt_cmat_free(c);
        det.re = 0.0;
        det.im = 0.0;
        return det;
    }
    for (i = 0; i < c->rows; i++) {
        double dr = c->re[i * c->rows + i];
        double di = c->im[i * c->rows + i];
        double nr = det.re * dr - det.im * di;
        double ni = det.re * di + det.im * dr;
        det.re = nr;
        det.im = ni;
    }
    if (c->det_sign < 0) {
        det.re = -det.re;
        det.im = -det.im;
    }
    vt_cmat_free(c);
    return det;
}