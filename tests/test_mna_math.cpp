#include "matrix.h"

#include <cmath>
#include <cstdio>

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

int main(void) {
    test_real_lu_solve();
    test_partial_pivoting();
    test_singular_detection();
    test_determinant();
    test_complex_lu();

    if (g_failures != 0) {
        std::printf("matrix tests: %d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("matrix tests: all passed\n");
    return 0;
}