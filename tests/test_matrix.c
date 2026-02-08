/**
 * @file test_matrix.c
 * @brief Unit tests for Matrix operations
 */

#include "unity.h"
#include "matrix.h"
#include <math.h>

void setUp(void) {}
void tearDown(void) {}

void test_mat6x6_identity(void)
{
    double A[6][6];
    mat6x6_identity(A);
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            if (i == j) {
                TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, A[i][j]);
            } else {
                TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, A[i][j]);
            }
        }
    }
}

void test_mat6x6_zero(void)
{
    double A[6][6];
    mat6x6_zero(A);
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, A[i][j]);
        }
    }
}

void test_mat6x6_add(void)
{
    double A[6][6], B[6][6], C[6][6];
    mat6x6_identity(A);
    mat6x6_identity(B);
    mat6x6_add(A, B, C);
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            if (i == j) {
                TEST_ASSERT_DOUBLE_WITHIN(1e-10, 2.0, C[i][j]);
            } else {
                TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, C[i][j]);
            }
        }
    }
}

void test_mat6x6_subtract(void)
{
    double A[6][6], B[6][6], C[6][6];
    mat6x6_identity(A);
    mat6x6_identity(B);
    mat6x6_scale(B, 0.5, B);
    mat6x6_subtract(A, B, C);
    
    for (int i = 0; i < 6; i++) {
        if (i < 6) {
            TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.5, C[i][i]);
        }
    }
}

void test_mat6x6_multiply_identity(void)
{
    double A[6][6], I[6][6], C[6][6];
    mat6x6_identity(I);
    
    /* Create a test matrix */
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            A[i][j] = (double)(i * 6 + j);
        }
    }
    
    mat6x6_multiply(A, I, C);
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            TEST_ASSERT_DOUBLE_WITHIN(1e-10, A[i][j], C[i][j]);
        }
    }
}

void test_mat6x6_transpose(void)
{
    double A[6][6], AT[6][6];
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            A[i][j] = (double)(i * 6 + j);
        }
    }
    
    mat6x6_transpose(A, AT);
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            TEST_ASSERT_DOUBLE_WITHIN(1e-10, A[i][j], AT[j][i]);
        }
    }
}

void test_mat3x3_identity(void)
{
    double A[3][3];
    mat3x3_identity(A);
    
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            if (i == j) {
                TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, A[i][j]);
            } else {
                TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, A[i][j]);
            }
        }
    }
}

void test_mat3x3_inverse(void)
{
    double A[3][3] = {
        {1.0, 2.0, 3.0},
        {0.0, 1.0, 4.0},
        {5.0, 6.0, 0.0}
    };
    double A_inv[3][3];
    
    int result = mat3x3_inverse(A, A_inv);
    TEST_ASSERT_EQUAL_INT(1, result);
    
    /* Verify A * A_inv = I */
    double I[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            I[i][j] = 0.0;
            for (int k = 0; k < 3; k++) {
                I[i][j] += A[i][k] * A_inv[k][j];
            }
        }
    }
    
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            if (i == j) {
                TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1.0, I[i][j]);
            } else {
                TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.0, I[i][j]);
            }
        }
    }
}

void test_mat3x3_inverse_singular(void)
{
    double A[3][3] = {
        {1.0, 2.0, 3.0},
        {2.0, 4.0, 6.0},  /* Row 2 = 2 * Row 1 */
        {1.0, 1.0, 1.0}
    };
    double A_inv[3][3];
    
    int result = mat3x3_inverse(A, A_inv);
    TEST_ASSERT_EQUAL_INT(0, result);  /* Should fail for singular matrix */
}

void test_mat3x3_mul_vec(void)
{
    double A[3][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 2.0, 0.0},
        {0.0, 0.0, 3.0}
    };
    double v[3] = {1.0, 2.0, 3.0};
    double result[3];
    
    mat3x3_mul_vec(A, v, result);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, result[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 4.0, result[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 9.0, result[2]);
}

void test_mat6x3_transpose(void)
{
    double A[6][3];
    double AT[3][6];
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 3; j++) {
            A[i][j] = (double)(i * 3 + j);
        }
    }
    
    mat6x3_transpose(A, AT);
    
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 6; j++) {
            TEST_ASSERT_DOUBLE_WITHIN(1e-10, A[j][i], AT[i][j]);
        }
    }
}

void test_mat6x6_copy(void)
{
    double A[6][6], B[6][6];
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            A[i][j] = (double)(i * 6 + j);
        }
    }
    
    mat6x6_copy(A, B);
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            TEST_ASSERT_DOUBLE_WITHIN(1e-10, A[i][j], B[i][j]);
        }
    }
}

void test_mat6x6_scale(void)
{
    double A[6][6], B[6][6];
    mat6x6_identity(A);
    mat6x6_scale(A, 3.0, B);
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            if (i == j) {
                TEST_ASSERT_DOUBLE_WITHIN(1e-10, 3.0, B[i][j]);
            } else {
                TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, B[i][j]);
            }
        }
    }
}

int main(void)
{
    UNITY_BEGIN();
    
    RUN_TEST(test_mat6x6_identity);
    RUN_TEST(test_mat6x6_zero);
    RUN_TEST(test_mat6x6_add);
    RUN_TEST(test_mat6x6_subtract);
    RUN_TEST(test_mat6x6_multiply_identity);
    RUN_TEST(test_mat6x6_transpose);
    RUN_TEST(test_mat3x3_identity);
    RUN_TEST(test_mat3x3_inverse);
    RUN_TEST(test_mat3x3_inverse_singular);
    RUN_TEST(test_mat3x3_mul_vec);
    RUN_TEST(test_mat6x3_transpose);
    RUN_TEST(test_mat6x6_copy);
    RUN_TEST(test_mat6x6_scale);
    
    return UNITY_END();
}
