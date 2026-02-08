/**
 * @file matrix.c
 * @brief Matrix operations implementation
 */

#include "matrix.h"
#include <string.h>
#include <math.h>

void mat6x6_add(const double A[6][6], const double B[6][6], double C[6][6])
{
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            C[i][j] = A[i][j] + B[i][j];
        }
    }
}

void mat6x6_subtract(const double A[6][6], const double B[6][6], double C[6][6])
{
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            C[i][j] = A[i][j] - B[i][j];
        }
    }
}

void mat6x6_multiply(const double A[6][6], const double B[6][6], double C[6][6])
{
    double temp[6][6];
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            temp[i][j] = 0.0;
            for (int k = 0; k < 6; k++) {
                temp[i][j] += A[i][k] * B[k][j];
            }
        }
    }
    memcpy(C, temp, sizeof(temp));
}

void mat6x6_mul_6x3(const double A[6][6], const double B[6][3], double C[6][3])
{
    double temp[6][3];
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 3; j++) {
            temp[i][j] = 0.0;
            for (int k = 0; k < 6; k++) {
                temp[i][j] += A[i][k] * B[k][j];
            }
        }
    }
    memcpy(C, temp, sizeof(temp));
}

void mat6x6_transpose(const double A[6][6], double B[6][6])
{
    double temp[6][6];
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            temp[i][j] = A[j][i];
        }
    }
    memcpy(B, temp, sizeof(temp));
}

void mat6x3_transpose(const double A[6][3], double B[3][6])
{
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 6; j++) {
            B[i][j] = A[j][i];
        }
    }
}

void mat3x6_mul_6x6(const double A[3][6], const double B[6][6], double C[3][6])
{
    double temp[3][6];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 6; j++) {
            temp[i][j] = 0.0;
            for (int k = 0; k < 6; k++) {
                temp[i][j] += A[i][k] * B[k][j];
            }
        }
    }
    memcpy(C, temp, sizeof(temp));
}

void mat3x6_mul_6x3(const double A[3][6], const double B[6][3], double C[3][3])
{
    double temp[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            temp[i][j] = 0.0;
            for (int k = 0; k < 6; k++) {
                temp[i][j] += A[i][k] * B[k][j];
            }
        }
    }
    memcpy(C, temp, sizeof(temp));
}

void mat3x3_add(const double A[3][3], const double B[3][3], double C[3][3])
{
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            C[i][j] = A[i][j] + B[i][j];
        }
    }
}

void mat3x3_mul_vec(const double A[3][3], const double v[3], double result[3])
{
    double temp[3];
    for (int i = 0; i < 3; i++) {
        temp[i] = 0.0;
        for (int j = 0; j < 3; j++) {
            temp[i] += A[i][j] * v[j];
        }
    }
    memcpy(result, temp, sizeof(temp));
}

void mat6x3_mul_vec(const double A[6][3], const double v[3], double result[6])
{
    double temp[6];
    for (int i = 0; i < 6; i++) {
        temp[i] = 0.0;
        for (int j = 0; j < 3; j++) {
            temp[i] += A[i][j] * v[j];
        }
    }
    memcpy(result, temp, sizeof(temp));
}

int mat3x3_inverse(const double A[3][3], double B[3][3])
{
    /* Calculate determinant */
    double det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1])
               - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0])
               + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    
    if (fabs(det) < 1e-12) {
        return 0;  /* Singular matrix */
    }
    
    double inv_det = 1.0 / det;
    
    /* Calculate adjugate matrix and multiply by 1/det */
    B[0][0] = (A[1][1] * A[2][2] - A[1][2] * A[2][1]) * inv_det;
    B[0][1] = (A[0][2] * A[2][1] - A[0][1] * A[2][2]) * inv_det;
    B[0][2] = (A[0][1] * A[1][2] - A[0][2] * A[1][1]) * inv_det;
    
    B[1][0] = (A[1][2] * A[2][0] - A[1][0] * A[2][2]) * inv_det;
    B[1][1] = (A[0][0] * A[2][2] - A[0][2] * A[2][0]) * inv_det;
    B[1][2] = (A[0][2] * A[1][0] - A[0][0] * A[1][2]) * inv_det;
    
    B[2][0] = (A[1][0] * A[2][1] - A[1][1] * A[2][0]) * inv_det;
    B[2][1] = (A[0][1] * A[2][0] - A[0][0] * A[2][1]) * inv_det;
    B[2][2] = (A[0][0] * A[1][1] - A[0][1] * A[1][0]) * inv_det;
    
    return 1;
}

void mat6x6_identity(double A[6][6])
{
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            A[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
}

void mat6x6_zero(double A[6][6])
{
    memset(A, 0, 6 * 6 * sizeof(double));
}

void mat3x3_identity(double A[3][3])
{
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            A[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
}

void mat3x3_zero(double A[3][3])
{
    memset(A, 0, 3 * 3 * sizeof(double));
}

void mat6x6_copy(const double A[6][6], double B[6][6])
{
    memcpy(B, A, 6 * 6 * sizeof(double));
}

void mat3x3_copy(const double A[3][3], double B[3][3])
{
    memcpy(B, A, 3 * 3 * sizeof(double));
}

void mat6x6_scale(const double A[6][6], double s, double B[6][6])
{
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            B[i][j] = A[i][j] * s;
        }
    }
}

void mat6x6_ABAT(const double A[6][6], const double B[6][3], double C[6][6])
{
    /* C = A * B * B^T, but this doesn't seem right for the name */
    /* Actually compute C = A + B * B^T scaled - used for covariance */
    /* Let's compute A * B first, then result * B^T */
    double AB[6][3];
    double BT[3][6];
    
    mat6x6_mul_6x3(A, B, AB);
    mat6x3_transpose(B, BT);
    
    /* Now compute AB * BT (6x3 * 3x6 = 6x6) */
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            C[i][j] = 0.0;
            for (int k = 0; k < 3; k++) {
                C[i][j] += AB[i][k] * BT[k][j];
            }
        }
    }
}
