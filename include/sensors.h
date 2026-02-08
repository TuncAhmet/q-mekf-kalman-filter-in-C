/**
 * @file sensors.h
 * @brief Sensor models for gyroscope and magnetometer
 */

#ifndef SENSORS_H
#define SENSORS_H

#include "vector3.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Gyroscope configuration and data
 */
typedef struct {
    Vector3 measurement;    /**< Raw measurement (rad/s) */
    Vector3 bias;          /**< Current bias estimate (rad/s) */
    double noise_std;      /**< Measurement noise std dev (rad/s) */
    double bias_std;       /**< Bias random walk std dev (rad/s/sqrt(s)) */
} GyroData;

/**
 * @brief Magnetometer configuration and data
 */
typedef struct {
    Vector3 measurement;    /**< Raw measurement (normalized or uT) */
    Vector3 reference;      /**< Reference field in inertial frame */
    double noise_std;      /**< Measurement noise std dev */
} MagData;

/**
 * @brief Initialize gyroscope data structure
 * @param gyro Pointer to gyroscope data
 * @param noise_std Measurement noise standard deviation (rad/s)
 * @param bias_std Bias random walk standard deviation (rad/s/sqrt(s))
 */
void gyro_init(GyroData* gyro, double noise_std, double bias_std);

/**
 * @brief Set gyroscope measurement
 * @param gyro Pointer to gyroscope data
 * @param wx Angular velocity x (rad/s)
 * @param wy Angular velocity y (rad/s)
 * @param wz Angular velocity z (rad/s)
 */
void gyro_set_measurement(GyroData* gyro, double wx, double wy, double wz);

/**
 * @brief Get bias-corrected angular velocity
 * @param gyro Pointer to gyroscope data
 * @return Bias-corrected angular velocity
 */
Vector3 gyro_get_corrected(const GyroData* gyro);

/**
 * @brief Update gyroscope bias estimate
 * @param gyro Pointer to gyroscope data
 * @param bias_update Bias correction from Kalman filter
 */
void gyro_update_bias(GyroData* gyro, Vector3 bias_update);

/**
 * @brief Initialize magnetometer data structure
 * @param mag Pointer to magnetometer data
 * @param noise_std Measurement noise standard deviation
 * @param ref_x Reference field x component (inertial frame)
 * @param ref_y Reference field y component (inertial frame)
 * @param ref_z Reference field z component (inertial frame)
 */
void mag_init(MagData* mag, double noise_std, 
              double ref_x, double ref_y, double ref_z);

/**
 * @brief Set magnetometer measurement
 * @param mag Pointer to magnetometer data
 * @param mx Measured field x (body frame)
 * @param my Measured field y (body frame)
 * @param mz Measured field z (body frame)
 */
void mag_set_measurement(MagData* mag, double mx, double my, double mz);

/**
 * @brief Get normalized magnetometer measurement
 * @param mag Pointer to magnetometer data
 * @return Normalized measurement vector
 */
Vector3 mag_get_normalized(const MagData* mag);

/**
 * @brief Get normalized reference field
 * @param mag Pointer to magnetometer data
 * @return Normalized reference vector
 */
Vector3 mag_get_reference_normalized(const MagData* mag);

#ifdef __cplusplus
}
#endif

#endif /* SENSORS_H */
