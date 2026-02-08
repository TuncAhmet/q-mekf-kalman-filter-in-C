/**
 * @file test_kalman_filter.c
 * @brief Unit tests for Kalman filter
 */

#include "unity.h"
#include "kalman_filter.h"
#include "quaternion.h"
#include "vector3.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static KalmanState kf;
static KalmanConfig config;

void setUp(void)
{
    config.dt = 0.01;
    config.gyro_noise_std = 0.01;
    config.gyro_bias_std = 0.0001;
    config.mag_noise_std = 0.05;
    config.initial_attitude_std = 0.1;
    config.initial_bias_std = 0.01;
}

void tearDown(void) {}

void test_kf_init(void)
{
    int result = kf_init(&kf, &config);
    TEST_ASSERT_EQUAL_INT(0, result);
    
    /* Check quaternion is identity */
    Quaternion q = kf_get_quaternion(&kf);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, q.w);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, q.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, q.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, q.z);
    
    /* Check bias is zero */
    Vector3 bias = kf_get_gyro_bias(&kf);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, bias.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, bias.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, bias.z);
}

void test_kf_init_with_attitude(void)
{
    Vector3 axis = vec3_create(0.0, 0.0, 1.0);
    Quaternion q0 = quat_from_axis_angle(axis, M_PI / 4.0);
    
    int result = kf_init_with_attitude(&kf, &config, q0);
    TEST_ASSERT_EQUAL_INT(0, result);
    
    Quaternion q = kf_get_quaternion(&kf);
    TEST_ASSERT_TRUE(quat_equals(q, q0, 1e-10));
}

void test_kf_init_null(void)
{
    int result = kf_init(NULL, &config);
    TEST_ASSERT_EQUAL_INT(-1, result);
    
    result = kf_init(&kf, NULL);
    TEST_ASSERT_EQUAL_INT(-1, result);
}

void test_kf_predict_no_rotation(void)
{
    kf_init(&kf, &config);
    
    GyroData gyro;
    gyro_init(&gyro, 0.01, 0.001);
    gyro_set_measurement(&gyro, 0.0, 0.0, 0.0);
    
    kf_predict(&kf, &gyro);
    
    /* Quaternion should remain identity */
    Quaternion q = kf_get_quaternion(&kf);
    Quaternion id = quat_identity();
    TEST_ASSERT_TRUE(quat_equals(q, id, 1e-6));
}

void test_kf_predict_z_rotation(void)
{
    kf_init(&kf, &config);
    
    GyroData gyro;
    gyro_init(&gyro, 0.01, 0.001);
    /* 1 rad/s about z-axis */
    gyro_set_measurement(&gyro, 0.0, 0.0, 1.0);
    
    /* Run prediction for 100 steps (1 second) */
    for (int i = 0; i < 100; i++) {
        kf_predict(&kf, &gyro);
    }
    
    /* Should have rotated about 1 radian about z-axis */
    double roll, pitch, yaw;
    kf_get_euler(&kf, &roll, &pitch, &yaw);
    
    TEST_ASSERT_DOUBLE_WITHIN(0.1, 0.0, roll);
    TEST_ASSERT_DOUBLE_WITHIN(0.1, 0.0, pitch);
    TEST_ASSERT_DOUBLE_WITHIN(0.1, 1.0, yaw);
}

void test_kf_predict_covariance_grows(void)
{
    kf_init(&kf, &config);
    
    /* Get initial covariance */
    double cov_init[3][3];
    kf_get_attitude_covariance(&kf, cov_init);
    double trace_init = cov_init[0][0] + cov_init[1][1] + cov_init[2][2];
    
    GyroData gyro;
    gyro_init(&gyro, 0.01, 0.001);
    gyro_set_measurement(&gyro, 0.1, 0.1, 0.1);
    
    /* Run several predictions */
    for (int i = 0; i < 10; i++) {
        kf_predict(&kf, &gyro);
    }
    
    /* Get new covariance */
    double cov_new[3][3];
    kf_get_attitude_covariance(&kf, cov_new);
    double trace_new = cov_new[0][0] + cov_new[1][1] + cov_new[2][2];
    
    /* Covariance should grow due to process noise */
    TEST_ASSERT_TRUE(trace_new > trace_init);
}

void test_kf_update_reduces_covariance(void)
{
    kf_init(&kf, &config);
    
    /* Increase initial covariance */
    for (int i = 0; i < 3; i++) {
        kf.P[i][i] = 1.0;
    }
    
    /* Get initial covariance trace */
    double cov_init[3][3];
    kf_get_attitude_covariance(&kf, cov_init);
    double trace_init = cov_init[0][0] + cov_init[1][1] + cov_init[2][2];
    
    /* Setup magnetometer with aligned measurement (no innovation) */
    MagData mag;
    mag_init(&mag, 0.05, 1.0, 0.0, 0.0);  /* Reference pointing in x */
    mag_set_measurement(&mag, 1.0, 0.0, 0.0);  /* Also in x (identity rotation) */
    
    kf_update_mag(&kf, &mag);
    
    /* Get new covariance */
    double cov_new[3][3];
    kf_get_attitude_covariance(&kf, cov_new);
    double trace_new = cov_new[0][0] + cov_new[1][1] + cov_new[2][2];
    
    /* Covariance should reduce after update */
    TEST_ASSERT_TRUE(trace_new < trace_init);
}

void test_kf_get_euler(void)
{
    kf_init(&kf, &config);
    
    double roll, pitch, yaw;
    kf_get_euler(&kf, &roll, &pitch, &yaw);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, roll);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, pitch);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, yaw);
}

void test_kf_reset(void)
{
    kf_init(&kf, &config);
    
    /* Modify state */
    kf.gyro_bias = vec3_create(0.1, 0.1, 0.1);
    
    /* Reset with new attitude */
    Vector3 axis = vec3_create(0.0, 0.0, 1.0);
    Quaternion q0 = quat_from_axis_angle(axis, M_PI / 4.0);
    kf_reset(&kf, q0);
    
    /* Check quaternion is reset */
    Quaternion q = kf_get_quaternion(&kf);
    TEST_ASSERT_TRUE(quat_equals(q, q0, 1e-10));
    
    /* Check bias is reset */
    Vector3 bias = kf_get_gyro_bias(&kf);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, bias.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, bias.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, bias.z);
}

void test_kf_set_dt(void)
{
    kf_init(&kf, &config);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.01, kf.dt);
    
    kf_set_dt(&kf, 0.02);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.02, kf.dt);
}

void test_kf_get_bias_covariance(void)
{
    kf_init(&kf, &config);
    
    double cov[3][3];
    kf_get_bias_covariance(&kf, cov);
    
    /* Initial bias variance should be initial_bias_std^2 */
    double expected_var = config.initial_bias_std * config.initial_bias_std;
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, expected_var, cov[0][0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, expected_var, cov[1][1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, expected_var, cov[2][2]);
}

int main(void)
{
    UNITY_BEGIN();
    
    RUN_TEST(test_kf_init);
    RUN_TEST(test_kf_init_with_attitude);
    RUN_TEST(test_kf_init_null);
    RUN_TEST(test_kf_predict_no_rotation);
    RUN_TEST(test_kf_predict_z_rotation);
    RUN_TEST(test_kf_predict_covariance_grows);
    RUN_TEST(test_kf_update_reduces_covariance);
    RUN_TEST(test_kf_get_euler);
    RUN_TEST(test_kf_reset);
    RUN_TEST(test_kf_set_dt);
    RUN_TEST(test_kf_get_bias_covariance);
    
    return UNITY_END();
}
