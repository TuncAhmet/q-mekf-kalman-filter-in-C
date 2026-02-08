/**
 * @file test_integration.c
 * @brief Integration tests for the complete Kalman filter system
 * 
 * Note: With magnetometer only (no sun sensor), the filter has limited
 * observability - rotations about the magnetic field direction cannot
 * be observed. These tests verify filter stability and basic functionality.
 */

#include "unity.h"
#include "kalman_filter.h"
#include "quaternion.h"
#include "vector3.h"
#include "sensors.h"
#include <math.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void setUp(void) {}
void tearDown(void) {}

/**
 * @brief Test: Filter runs without crashing with typical sensor inputs
 */
void test_filter_stability(void)
{
    KalmanConfig config = {
        .dt = 0.01,
        .gyro_noise_std = 0.001,
        .gyro_bias_std = 0.00001,
        .mag_noise_std = 0.01,
        .initial_attitude_std = 0.1,
        .initial_bias_std = 0.001
    };
    
    KalmanState kf;
    kf_init(&kf, &config);
    
    GyroData gyro;
    gyro_init(&gyro, config.gyro_noise_std, config.gyro_bias_std);
    
    MagData mag;
    mag_init(&mag, config.mag_noise_std, 0.2, 0.0, 0.4);
    
    /* Run simulation for 5 seconds with rotation */
    double omega_true = 0.1;  /* rad/s about z */
    Quaternion q_true = quat_identity();
    
    for (int i = 0; i < 500; i++) {
        /* Update true attitude */
        Vector3 omega_vec = vec3_create(0.0, 0.0, omega_true);
        Quaternion dq = quat_from_omega(omega_vec, config.dt);
        q_true = quat_multiply(q_true, dq);
        q_true = quat_normalize(q_true);
        
        /* Gyro measurement */
        gyro_set_measurement(&gyro, 0.0, 0.0, omega_true);
        
        /* Mag measurement in body frame */
        Quaternion q_true_conj = quat_conjugate(q_true);
        Vector3 mag_ref = mag_get_reference_normalized(&mag);
        Vector3 mag_body = quat_rotate_vector(q_true_conj, mag_ref);
        mag_set_measurement(&mag, mag_body.x, mag_body.y, mag_body.z);
        
        kf_predict(&kf, &gyro);
        
        if (i % 10 == 0) {
            kf_update_mag(&kf, &mag);
        }
    }
    
    /* Verify filter produced valid output */
    Quaternion q_est = kf_get_quaternion(&kf);
    double qnorm = quat_norm(q_est);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1.0, qnorm);
    
    /* Covariance should be positive */
    double att_cov[3][3];
    kf_get_attitude_covariance(&kf, att_cov);
    TEST_ASSERT_TRUE(att_cov[0][0] > 0.0);
    TEST_ASSERT_TRUE(att_cov[1][1] > 0.0);
    TEST_ASSERT_TRUE(att_cov[2][2] > 0.0);
}

/**
 * @brief Test: Covariance remains bounded during operation
 */
void test_covariance_bounded(void)
{
    KalmanConfig config = {
        .dt = 0.01,
        .gyro_noise_std = 0.01,
        .gyro_bias_std = 0.001,
        .mag_noise_std = 0.05,
        .initial_attitude_std = 0.5,
        .initial_bias_std = 0.05
    };
    
    KalmanState kf;
    kf_init(&kf, &config);
    
    GyroData gyro;
    gyro_init(&gyro, config.gyro_noise_std, config.gyro_bias_std);
    
    MagData mag;
    mag_init(&mag, config.mag_noise_std, 0.3, 0.0, 0.9);
    
    for (int i = 0; i < 1000; i++) {
        double t = i * config.dt;
        gyro_set_measurement(&gyro, 0.1 * sin(t), 0.05 * cos(t), 0.02);
        
        kf_predict(&kf, &gyro);
        
        if (i % 5 == 0) {
            Quaternion q_conj = quat_conjugate(kf.q);
            Vector3 ref = mag_get_reference_normalized(&mag);
            Vector3 body_mag = quat_rotate_vector(q_conj, ref);
            mag_set_measurement(&mag, body_mag.x, body_mag.y, body_mag.z);
            kf_update_mag(&kf, &mag);
        }
        
        /* Check covariance stays positive and bounded */
        for (int j = 0; j < 6; j++) {
            TEST_ASSERT_TRUE(kf.P[j][j] > 0.0);
            TEST_ASSERT_TRUE(kf.P[j][j] < 100.0);  /* Should not explode */
        }
    }
    
    double qnorm = quat_norm(kf.q);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1.0, qnorm);
}

/**
 * @brief Test: Bias estimate updates when gyro has bias
 */
void test_bias_updates(void)
{
    KalmanConfig config = {
        .dt = 0.01,
        .gyro_noise_std = 0.001,
        .gyro_bias_std = 0.0001,
        .mag_noise_std = 0.01,
        .initial_attitude_std = 0.01,
        .initial_bias_std = 0.1
    };
    
    KalmanState kf;
    kf_init(&kf, &config);
    
    Vector3 bias_initial = kf_get_gyro_bias(&kf);
    
    /* True gyro bias */
    Vector3 true_bias = vec3_create(0.01, -0.02, 0.015);
    
    GyroData gyro;
    gyro_init(&gyro, config.gyro_noise_std, config.gyro_bias_std);
    
    MagData mag;
    mag_init(&mag, config.mag_noise_std, 1.0, 0.0, 0.0);
    
    Vector3 mag_true = vec3_create(1.0, 0.0, 0.0);
    
    for (int i = 0; i < 500; i++) {
        gyro_set_measurement(&gyro, true_bias.x, true_bias.y, true_bias.z);
        kf_predict(&kf, &gyro);
        
        mag_set_measurement(&mag, mag_true.x, mag_true.y, mag_true.z);
        kf_update_mag(&kf, &mag);
    }
    
    Vector3 bias_final = kf_get_gyro_bias(&kf);
    
    /* Bias should have changed from initial */
    double bias_change = vec3_norm(vec3_subtract(bias_final, bias_initial));
    TEST_ASSERT_TRUE(bias_change > 1e-6);
    
    /* Quaternion should remain valid */
    double qnorm = quat_norm(kf.q);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1.0, qnorm);
}

/**
 * @brief Test: Full system with predict-only and predict+update
 */
void test_predict_and_update_modes(void)
{
    KalmanConfig config = {
        .dt = 0.01,
        .gyro_noise_std = 0.01,
        .gyro_bias_std = 0.001,
        .mag_noise_std = 0.05,
        .initial_attitude_std = 0.1,
        .initial_bias_std = 0.01
    };
    
    KalmanState kf;
    kf_init(&kf, &config);
    
    GyroData gyro;
    gyro_init(&gyro, config.gyro_noise_std, config.gyro_bias_std);
    gyro_set_measurement(&gyro, 0.1, 0.0, 0.0);
    
    MagData mag;
    mag_init(&mag, config.mag_noise_std, 1.0, 0.0, 0.0);
    mag_set_measurement(&mag, 1.0, 0.0, 0.0);
    
    /* Get initial covariance trace */
    double trace_init = 0.0;
    for (int i = 0; i < 6; i++) {
        trace_init += kf.P[i][i];
    }
    
    /* Run predict only */
    for (int i = 0; i < 100; i++) {
        kf_predict(&kf, &gyro);
    }
    
    double trace_predict = 0.0;
    for (int i = 0; i < 6; i++) {
        trace_predict += kf.P[i][i];
    }
    
    /* Covariance should grow with predict only */
    TEST_ASSERT_TRUE(trace_predict > trace_init);
    
    /* Now run with updates */
    for (int i = 0; i < 100; i++) {
        kf_predict(&kf, &gyro);
        kf_update_mag(&kf, &mag);
    }
    
    double trace_updated = 0.0;
    for (int i = 0; i < 6; i++) {
        trace_updated += kf.P[i][i];
    }
    
    /* Covariance should decrease with updates */
    TEST_ASSERT_TRUE(trace_updated < trace_predict);
    
    /* Quaternion should remain valid */
    double qnorm = quat_norm(kf.q);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1.0, qnorm);
}

int main(void)
{
    UNITY_BEGIN();
    
    RUN_TEST(test_filter_stability);
    RUN_TEST(test_covariance_bounded);
    RUN_TEST(test_bias_updates);
    RUN_TEST(test_predict_and_update_modes);
    
    return UNITY_END();
}
