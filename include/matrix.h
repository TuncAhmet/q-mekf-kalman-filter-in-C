/**
 * @file matrix.h
 * @brief Matrix operations for Kalman filter
 */

#ifndef MATRIX_H
#define MATRIX_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Add two 6x6 matrices: C = A + B
 */
void mat6x6_add(const double A[6][6], const double B[6][6], double C[6][6]);

/**
 * @brief Subtract two 6x6 matrices: C = A - B
 */
void mat6x6_subtract(const double A[6][6], const double B[6][6], double C[6][6]);

/**
 * @brief Multiply two 6x6 matrices: C = A * B
 */
void mat6x6_multiply(const double A[6][6], const double B[6][6], double C[6][6]);

/**
 * @brief Multiply 6x6 matrix by 6x3 matrix: C = A * B
 */
void mat6x6_mul_6x3(const double A[6][6], const double B[6][3], double C[6][3]);

/**
 * @brief Transpose 6x6 matrix: B = A^T
 */
void mat6x6_transpose(const double A[6][6], double B[6][6]);

/**
 * @brief Transpose 6x3 matrix to 3x6: B = A^T
 */
void mat6x3_transpose(const double A[6][3], double B[3][6]);

/**
 * @brief Multiply 3x6 matrix by 6x6 matrix: C = A * B
 */
void mat3x6_mul_6x6(const double A[3][6], const double B[6][6], double C[3][6]);

/**
 * @brief Multiply 3x6 matrix by 6x3 matrix: C = A * B
 */
void mat3x6_mul_6x3(const double A[3][6], const double B[6][3], double C[3][3]);

/**
 * @brief Add two 3x3 matrices: C = A + B
 */
void mat3x3_add(const double A[3][3], const double B[3][3], double C[3][3]);

/**
 * @brief Multiply 3x3 matrix by vector: result = A * v
 */
void mat3x3_mul_vec(const double A[3][3], const double v[3], double result[3]);

/**
 * @brief Multiply 6x3 matrix by vector: result = A * v
 */
void mat6x3_mul_vec(const double A[6][3], const double v[3], double result[6]);

/**
 * @brief Invert 3x3 matrix: B = A^(-1)
 * @return 1 on success, 0 if matrix is singular
 */
int mat3x3_inverse(const double A[3][3], double B[3][3]);

/**
 * @brief Set 6x6 matrix to identity
 */
void mat6x6_identity(double A[6][6]);

/**
 * @brief Set 6x6 matrix to zero
 */
void mat6x6_zero(double A[6][6]);

/**
 * @brief Set 3x3 matrix to identity
 */
void mat3x3_identity(double A[3][3]);

/**
 * @brief Set 3x3 matrix to zero
 */
void mat3x3_zero(double A[3][3]);

/**
 * @brief Copy 6x6 matrix: B = A
 */
void mat6x6_copy(const double A[6][6], double B[6][6]);

/**
 * @brief Copy 3x3 matrix: B = A
 */
void mat3x3_copy(const double A[3][3], double B[3][3]);

/**
 * @brief Scale 6x6 matrix: B = s * A
 */
void mat6x6_scale(const double A[6][6], double s, double B[6][6]);

/**
 * @brief Multiply 6x6 matrix by 6x3 matrix, then by 3x6: C = A * B * B^T
 * Helper for covariance propagation
 */
void mat6x6_ABAT(const double A[6][6], const double B[6][3], double C[6][6]);

#ifdef __cplusplus
}
#endif

#endif /* MATRIX_H */
