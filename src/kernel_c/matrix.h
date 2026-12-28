#ifndef VT_MATRIX_H
#define VT_MATRIX_H

#ifdef __cplusplus
extern "C" {
#endif

/* Dense real matrix, row-major contiguous storage. After vt_mat_lu_factor
   succeeds, data holds the packed L|U factors and piv holds the row
   permutation applied during partial pivoting. */
typedef struct vt_mat {
    int rows;
    int cols;
    double *data;
    int *piv;
    int factored;
    int det_sign;
} vt_mat;

/* Dense complex matrix, row-major contiguous storage. */
typedef struct vt_cmat {
    int rows;
    int cols;
    double *re;
    double *im;
    int *piv;
    int factored;
    int det_sign;
} vt_cmat;

typedef struct vt_cdx {
    double re;
    double im;
} vt_cdx;

vt_mat *vt_mat_new(int rows, int cols);
void vt_mat_free(vt_mat *m);
void vt_mat_zero(vt_mat *m);
int vt_mat_set(vt_mat *m, int r, int c, double v);
double vt_mat_get(const vt_mat *m, int r, int c);
void vt_mat_add(vt_mat *m, int r, int c, double v);

/* In-place LU decomposition with partial pivoting on square matrices.
   Returns 0 on success, -1 if the matrix is not square or a pivot below
   1e-14 times the matrix scale is found (numerically singular). */
int vt_mat_lu_factor(vt_mat *m);

/* Solves A x = b using factors from the last vt_mat_lu_factor call.
   Returns 0 on success, -1 if not factored or singular. */
int vt_mat_lu_solve(const vt_mat *m, const double *b, double *x);

/* Determinant of a copy of A; input matrix is left untouched.
   Returns 0.0 for a singular matrix. */
double vt_mat_det(const vt_mat *m);

vt_cmat *vt_cmat_new(int rows, int cols);
void vt_cmat_free(vt_cmat *m);
void vt_cmat_zero(vt_cmat *m);
void vt_cmat_set(vt_cmat *m, int r, int c, double re, double im);
void vt_cmat_get(const vt_cmat *m, int r, int c, double *re, double *im);
void vt_cmat_add(vt_cmat *m, int r, int c, double re, double im);

/* In-place complex LU with partial pivoting on the pivot magnitude.
   Returns 0 on success, -1 if not square or numerically singular. */
int vt_cmat_lu_factor(vt_cmat *m);

/* Solves A x = b using factors from the last vt_cmat_lu_factor call.
   Returns 0 on success, -1 if not factored or singular. */
int vt_cmat_lu_solve(const vt_cmat *m, const vt_cdx *b, vt_cdx *x);

/* Determinant of a copy of A; input matrix is left untouched.
   Returns 0 for a singular matrix. */
vt_cdx vt_cmat_det(const vt_cmat *m);

#ifdef __cplusplus
}
#endif

#endif /* VT_MATRIX_H */