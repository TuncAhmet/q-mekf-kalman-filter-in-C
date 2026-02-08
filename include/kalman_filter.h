/**
 * @file kalman_filter.h
 * @brief Multiplicative Extended Kalman Filter for attitude estimation
 * 
 * State vector: [attitude_error (3), gyro_bias (3)]
 * Attitude represented as unit quaternion
 */

#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include "quaternion.h"
#include "vector3.h"
#include "sensors.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Kalman filter state structure
 */
typedef struct {
    Quaternion q;           /**< Attitude quaternion (body to inertial) */
    Vector3 gyro_bias;      /**< Gyroscope bias estimate (rad/s) */
    double P[6][6];         /**< Error covariance matrix */
    double Q[6][6];         /**< Process noise covariance */
    double R[3][3];         /**< Measurement noise covariance */
    double dt;              /**< Time step (s) */
} KalmanState;

/**
 * @brief Kalman filter configuration
 */
typedef struct {
    double dt;                      /**< Time step (s) */
    double gyro_noise_std;          /**< Gyro measurement noise (rad/s) */
    double gyro_bias_std;           /**< Gyro bias random walk (rad/s/sqrt(s)) */
    double mag_noise_std;           /**< Magnetometer noise std dev */
    double initial_attitude_std;    /**< Initial attitude uncertainty (rad) */
    double initial_bias_std;        /**< Initial bias uncertainty (rad/s) */
} KalmanConfig;

/**
 * @brief Initialize Kalman filter with default configuration
 * @param kf Pointer to Kalman filter state
 * @param config Pointer to configuration
 * @return 0 on success, -1 on failure
 */
int kf_init(KalmanState* kf, const KalmanConfig* config);

/**
 * @brief Initialize Kalman filter with specific initial attitude
 * @param kf Pointer to Kalman filter state
 * @param config Pointer to configuration
 * @param q0 Initial attitude quaternion
 * @return 0 on success, -1 on failure
 */
int kf_init_with_attitude(KalmanState* kf, const KalmanConfig* config, Quaternion q0);

/**
 * @brief Prediction step using gyroscope measurement
 * @param kf Pointer to Kalman filter state
 * @param gyro Gyroscope data (bias will be subtracted internally)
 */
void kf_predict(KalmanState* kf, const GyroData* gyro);

/**
 * @brief Update step using magnetometer measurement
 * @param kf Pointer to Kalman filter state
 * @param mag Magnetometer data (includes reference field)
 */
void kf_update_mag(KalmanState* kf, const MagData* mag);

/**
 * @brief Get current attitude quaternion
 * @param kf Pointer to Kalman filter state
 * @return Current attitude quaternion
 */
Quaternion kf_get_quaternion(const KalmanState* kf);

/**
 * @brief Get current attitude as Euler angles (ZYX convention)
 * @param kf Pointer to Kalman filter state
 * @param roll Output roll angle (rad)
 * @param pitch Output pitch angle (rad)
 * @param yaw Output yaw angle (rad)
 */
void kf_get_euler(const KalmanState* kf, double* roll, double* pitch, double* yaw);

/**
 * @brief Get current gyroscope bias estimate
 * @param kf Pointer to Kalman filter state
 * @return Gyroscope bias estimate
 */
Vector3 kf_get_gyro_bias(const KalmanState* kf);

/**
 * @brief Get attitude covariance (3x3 upper-left block of P)
 * @param kf Pointer to Kalman filter state
 * @param cov Output 3x3 covariance matrix
 */
void kf_get_attitude_covariance(const KalmanState* kf, double cov[3][3]);

/**
 * @brief Get bias covariance (3x3 lower-right block of P)
 * @param kf Pointer to Kalman filter state
 * @param cov Output 3x3 covariance matrix
 */
void kf_get_bias_covariance(const KalmanState* kf, double cov[3][3]);

/**
 * @brief Reset filter to initial state with given attitude
 * @param kf Pointer to Kalman filter state
 * @param q0 Initial attitude quaternion
 */
void kf_reset(KalmanState* kf, Quaternion q0);

/**
 * @brief Set time step
 * @param kf Pointer to Kalman filter state
 * @param dt New time step (s)
 */
void kf_set_dt(KalmanState* kf, double dt);

#ifdef __cplusplus
}
#endif

#endif /* KALMAN_FILTER_H */
