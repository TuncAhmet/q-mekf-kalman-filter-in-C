/**
 * @file test_quaternion.c
 * @brief Unit tests for Quaternion operations
 */

#include "unity.h"
#include "quaternion.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void setUp(void) {}
void tearDown(void) {}

void test_quat_identity(void)
{
    Quaternion q = quat_identity();
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, q.w);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, q.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, q.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, q.z);
}

void test_quat_create(void)
{
    Quaternion q = quat_create(0.5, 0.5, 0.5, 0.5);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.5, q.w);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.5, q.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.5, q.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.5, q.z);
}

void test_quat_from_axis_angle(void)
{
    /* 90 degree rotation about z-axis */
    Vector3 axis = vec3_create(0.0, 0.0, 1.0);
    Quaternion q = quat_from_axis_angle(axis, M_PI / 2.0);
    
    /* q = [cos(45°), 0, 0, sin(45°)] */
    double c = cos(M_PI / 4.0);
    double s = sin(M_PI / 4.0);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, c, q.w);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, q.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, q.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, s, q.z);
}

void test_quat_norm(void)
{
    Quaternion q = quat_create(0.5, 0.5, 0.5, 0.5);
    double n = quat_norm(q);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, n);
}

void test_quat_normalize(void)
{
    Quaternion q = quat_create(1.0, 1.0, 1.0, 1.0);
    Quaternion n = quat_normalize(q);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, quat_norm(n));
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.5, n.w);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.5, n.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.5, n.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.5, n.z);
}

void test_quat_conjugate(void)
{
    Quaternion q = quat_create(0.5, 0.5, 0.5, 0.5);
    Quaternion c = quat_conjugate(q);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.5, c.w);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, -0.5, c.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, -0.5, c.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, -0.5, c.z);
}

void test_quat_multiply_identity(void)
{
    Quaternion q = quat_create(0.5, 0.5, 0.5, 0.5);
    Quaternion id = quat_identity();
    
    Quaternion r1 = quat_multiply(q, id);
    Quaternion r2 = quat_multiply(id, q);
    
    TEST_ASSERT_TRUE(quat_equals(q, r1, 1e-10));
    TEST_ASSERT_TRUE(quat_equals(q, r2, 1e-10));
}

void test_quat_multiply_inverse(void)
{
    Quaternion q = quat_normalize(quat_create(1.0, 2.0, 3.0, 4.0));
    Quaternion q_conj = quat_conjugate(q);
    
    /* For unit quaternion, q * q* = identity */
    Quaternion result = quat_multiply(q, q_conj);
    Quaternion id = quat_identity();
    
    TEST_ASSERT_TRUE(quat_equals(result, id, 1e-10));
}

void test_quat_rotate_vector_identity(void)
{
    Quaternion q = quat_identity();
    Vector3 v = vec3_create(1.0, 2.0, 3.0);
    
    Vector3 rotated = quat_rotate_vector(q, v);
    
    TEST_ASSERT_TRUE(vec3_equals(v, rotated, 1e-10));
}

void test_quat_rotate_vector_90z(void)
{
    /* 90 degree rotation about z-axis */
    Vector3 axis = vec3_create(0.0, 0.0, 1.0);
    Quaternion q = quat_from_axis_angle(axis, M_PI / 2.0);
    
    Vector3 v = vec3_create(1.0, 0.0, 0.0);
    Vector3 rotated = quat_rotate_vector(q, v);
    
    /* x-axis rotated 90° about z should give y-axis */
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, rotated.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, rotated.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, rotated.z);
}

void test_quat_rotate_vector_180x(void)
{
    /* 180 degree rotation about x-axis */
    Vector3 axis = vec3_create(1.0, 0.0, 0.0);
    Quaternion q = quat_from_axis_angle(axis, M_PI);
    
    Vector3 v = vec3_create(0.0, 1.0, 0.0);
    Vector3 rotated = quat_rotate_vector(q, v);
    
    /* y-axis rotated 180° about x should give -y */
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, rotated.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, -1.0, rotated.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, rotated.z);
}

void test_quat_to_rotation_matrix(void)
{
    /* Test with identity quaternion */
    Quaternion q = quat_identity();
    double R[3][3];
    quat_to_rotation_matrix(q, R);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, R[0][0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, R[0][1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, R[0][2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, R[1][0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, R[1][1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, R[1][2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, R[2][0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, R[2][1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, R[2][2]);
}

void test_quat_to_euler_identity(void)
{
    Quaternion q = quat_identity();
    double roll, pitch, yaw;
    quat_to_euler(q, &roll, &pitch, &yaw);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, roll);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, pitch);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, yaw);
}

void test_quat_to_euler_90z(void)
{
    /* 90 degree yaw */
    Vector3 axis = vec3_create(0.0, 0.0, 1.0);
    Quaternion q = quat_from_axis_angle(axis, M_PI / 2.0);
    
    double roll, pitch, yaw;
    quat_to_euler(q, &roll, &pitch, &yaw);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, roll);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, pitch);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, M_PI / 2.0, yaw);
}

void test_quat_from_omega(void)
{
    /* Small angular velocity about z-axis */
    Vector3 omega = vec3_create(0.0, 0.0, 0.1);
    double dt = 0.01;
    
    Quaternion dq = quat_from_omega(omega, dt);
    
    /* Should be very close to identity with small rotation */
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1.0, quat_norm(dq));
    TEST_ASSERT_TRUE(dq.w > 0.999);  /* Close to identity */
}

void test_quat_from_error(void)
{
    Vector3 error = vec3_create(0.0, 0.0, 0.1);
    Quaternion q = quat_from_error(error);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, quat_norm(q));
}

void test_quat_apply_error(void)
{
    Quaternion q = quat_identity();
    Vector3 error = vec3_create(0.0, 0.0, 0.1);
    
    Quaternion q_new = quat_apply_error(q, error);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, quat_norm(q_new));
    TEST_ASSERT_FALSE(quat_equals(q, q_new, 1e-6));  /* Should be different */
}

void test_quat_equals(void)
{
    Quaternion a = quat_create(0.5, 0.5, 0.5, 0.5);
    Quaternion b = quat_create(0.5, 0.5, 0.5, 0.5);
    Quaternion neg_a = quat_create(-0.5, -0.5, -0.5, -0.5);
    
    TEST_ASSERT_TRUE(quat_equals(a, b, 1e-10));
    TEST_ASSERT_TRUE(quat_equals(a, neg_a, 1e-10));  /* q and -q represent same rotation */
}

void test_vec3_skew(void)
{
    Vector3 v = vec3_create(1.0, 2.0, 3.0);
    double S[3][3];
    vec3_skew(v, S);
    
    /* Check skew-symmetric properties */
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, S[0][0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, -3.0, S[0][1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 2.0, S[0][2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 3.0, S[1][0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, S[1][1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, -1.0, S[1][2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, -2.0, S[2][0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, S[2][1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, S[2][2]);
}

int main(void)
{
    UNITY_BEGIN();
    
    RUN_TEST(test_quat_identity);
    RUN_TEST(test_quat_create);
    RUN_TEST(test_quat_from_axis_angle);
    RUN_TEST(test_quat_norm);
    RUN_TEST(test_quat_normalize);
    RUN_TEST(test_quat_conjugate);
    RUN_TEST(test_quat_multiply_identity);
    RUN_TEST(test_quat_multiply_inverse);
    RUN_TEST(test_quat_rotate_vector_identity);
    RUN_TEST(test_quat_rotate_vector_90z);
    RUN_TEST(test_quat_rotate_vector_180x);
    RUN_TEST(test_quat_to_rotation_matrix);
    RUN_TEST(test_quat_to_euler_identity);
    RUN_TEST(test_quat_to_euler_90z);
    RUN_TEST(test_quat_from_omega);
    RUN_TEST(test_quat_from_error);
    RUN_TEST(test_quat_apply_error);
    RUN_TEST(test_quat_equals);
    RUN_TEST(test_vec3_skew);
    
    return UNITY_END();
}
