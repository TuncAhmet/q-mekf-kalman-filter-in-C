/**
 * @file main.c
 * @brief Example application demonstrating the Kalman filter
 */

#include <stdio.h>
#include <math.h>
#include "kalman_filter.h"
#include "quaternion.h"
#include "vector3.h"
#include "sensors.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define RAD_TO_DEG (180.0 / M_PI)

int main(void)
{
    printf("===========================================\n");
    printf("  Kalman Filter for 1U CubeSat ADCS\n");
    printf("  Quaternion-Based MEKF Demo\n");
    printf("===========================================\n\n");
    
    /* Configure the filter */
    KalmanConfig config = {
        .dt = 0.01,                     /* 100 Hz update rate */
        .gyro_noise_std = 0.001,        /* rad/s */
        .gyro_bias_std = 0.00001,       /* rad/s/sqrt(s) */
        .mag_noise_std = 0.01,          /* normalized */
        .initial_attitude_std = 0.5,    /* rad (~28 deg) */
        .initial_bias_std = 0.01        /* rad/s */
    };
    
    /* Initialize Kalman filter */
    KalmanState kf;
    if (kf_init(&kf, &config) != 0) {
        printf("ERROR: Failed to initialize Kalman filter\n");
        return 1;
    }
    printf("Kalman filter initialized.\n");
    printf("  Time step: %.3f s\n", config.dt);
    printf("  Gyro noise: %.4f rad/s\n", config.gyro_noise_std);
    printf("  Mag noise: %.4f\n\n", config.mag_noise_std);
    
    /* Initialize sensors */
    GyroData gyro;
    gyro_init(&gyro, config.gyro_noise_std, config.gyro_bias_std);
    
    MagData mag;
    /* Reference magnetic field (Earth field approximation) */
    /* Horizontal component: 0.2, Vertical component: 0.4 (pointing down) */
    mag_init(&mag, config.mag_noise_std, 0.2, 0.0, 0.4);
    
    printf("Reference magnetic field: [%.2f, %.2f, %.2f]\n",
           mag.reference.x, mag.reference.y, mag.reference.z);
    
    /* Simulation parameters */
    double sim_time = 10.0;  /* seconds */
    int steps = (int)(sim_time / config.dt);
    
    /* True angular velocity (rad/s) - slow tumble */
    Vector3 omega_true = vec3_create(0.05, 0.02, 0.1);
    
    /* True attitude (starts at identity) */
    Quaternion q_true = quat_identity();
    
    printf("\nTrue angular velocity: [%.3f, %.3f, %.3f] rad/s\n",
           omega_true.x, omega_true.y, omega_true.z);
    printf("\nStarting simulation for %.1f seconds...\n\n", sim_time);
    
    printf("Time(s)   True Roll  True Pitch  True Yaw   Est Roll   Est Pitch  Est Yaw    Error(deg)\n");
    printf("-----------------------------------------------------------------------------------------\n");
    
    for (int i = 0; i < steps; i++) {
        /* Update true attitude */
        Quaternion dq = quat_from_omega(omega_true, config.dt);
        q_true = quat_multiply(q_true, dq);
        q_true = quat_normalize(q_true);
        
        /* Simulate gyro measurement (true omega + bias noise) */
        /* For simplicity, just use true omega */
        gyro_set_measurement(&gyro, 
                            omega_true.x,
                            omega_true.y, 
                            omega_true.z);
        
        /* Simulate magnetometer measurement */
        /* Rotate reference field to body frame using true attitude */
        Quaternion q_true_conj = quat_conjugate(q_true);
        Vector3 mag_ref = mag_get_reference_normalized(&mag);
        Vector3 mag_body = quat_rotate_vector(q_true_conj, mag_ref);
        mag_set_measurement(&mag, mag_body.x, mag_body.y, mag_body.z);
        
        /* === Kalman Filter === */
        kf_predict(&kf, &gyro);
        
        /* Magnetometer update every 10 steps (10 Hz) */
        if (i % 10 == 0) {
            kf_update_mag(&kf, &mag);
        }
        
        /* Print results every 100 steps (1 Hz) */
        if (i % 100 == 0) {
            double time = i * config.dt;
            
            /* True Euler angles */
            double true_roll, true_pitch, true_yaw;
            quat_to_euler(q_true, &true_roll, &true_pitch, &true_yaw);
            
            /* Estimated Euler angles */
            double est_roll, est_pitch, est_yaw;
            kf_get_euler(&kf, &est_roll, &est_pitch, &est_yaw);
            
            /* Compute attitude error */
            Quaternion q_est = kf_get_quaternion(&kf);
            Quaternion q_est_conj = quat_conjugate(q_est);
            Quaternion q_error = quat_multiply(q_true, q_est_conj);
            double error_deg = 2.0 * acos(fabs(q_error.w)) * RAD_TO_DEG;
            
            printf("%6.2f    %8.2f   %9.2f  %8.2f   %8.2f   %9.2f  %8.2f   %8.2f\n",
                   time,
                   true_roll * RAD_TO_DEG,
                   true_pitch * RAD_TO_DEG,
                   true_yaw * RAD_TO_DEG,
                   est_roll * RAD_TO_DEG,
                   est_pitch * RAD_TO_DEG,
                   est_yaw * RAD_TO_DEG,
                   error_deg);
        }
    }
    
    printf("\n===========================================\n");
    printf("  Simulation Complete\n");
    printf("===========================================\n\n");
    
    /* Final results */
    printf("Final Gyro Bias Estimate:\n");
    Vector3 bias = kf_get_gyro_bias(&kf);
    printf("  [%.6f, %.6f, %.6f] rad/s\n\n", bias.x, bias.y, bias.z);
    
    printf("Final Attitude Covariance (std dev):\n");
    double att_cov[3][3];
    kf_get_attitude_covariance(&kf, att_cov);
    printf("  Roll:  %.4f deg\n", sqrt(att_cov[0][0]) * RAD_TO_DEG);
    printf("  Pitch: %.4f deg\n", sqrt(att_cov[1][1]) * RAD_TO_DEG);
    printf("  Yaw:   %.4f deg\n\n", sqrt(att_cov[2][2]) * RAD_TO_DEG);
    
    return 0;
}
