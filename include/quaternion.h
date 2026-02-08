/**
 * @file quaternion.h
 * @brief Quaternion operations for attitude representation
 * 
 * Quaternion convention: q = [w, x, y, z] where w is the scalar part
 * Represents rotation from body frame to inertial frame
 */

#ifndef QUATERNION_H
#define QUATERNION_H

#include "vector3.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Quaternion structure
 * Convention: q = w + xi + yj + zk
 */
typedef struct {
    double w;  /**< Scalar part */
    double x;  /**< i component */
    double y;  /**< j component */
    double z;  /**< k component */
} Quaternion;

/**
 * @brief Create identity quaternion (no rotation)
 */
Quaternion quat_identity(void);

/**
 * @brief Create quaternion from components
 */
Quaternion quat_create(double w, double x, double y, double z);

/**
 * @brief Create quaternion from axis-angle representation
 * @param axis Unit axis of rotation
 * @param angle Rotation angle in radians
 */
Quaternion quat_from_axis_angle(Vector3 axis, double angle);

/**
 * @brief Create small-angle quaternion from angular velocity
 * @param omega Angular velocity vector (rad/s)
 * @param dt Time step (s)
 * @return Quaternion representing rotation over dt
 */
Quaternion quat_from_omega(Vector3 omega, double dt);

/**
 * @brief Hamilton product: result = p * q
 * @note Non-commutative: p * q != q * p
 */
Quaternion quat_multiply(Quaternion p, Quaternion q);

/**
 * @brief Quaternion conjugate: q* = [w, -x, -y, -z]
 */
Quaternion quat_conjugate(Quaternion q);

/**
 * @brief Normalize quaternion to unit length
 */
Quaternion quat_normalize(Quaternion q);

/**
 * @brief Get quaternion norm
 */
double quat_norm(Quaternion q);

/**
 * @brief Rotate vector by quaternion: v' = q * v * q^(-1)
 * @param q Unit quaternion
 * @param v Vector to rotate
 * @return Rotated vector
 */
Vector3 quat_rotate_vector(Quaternion q, Vector3 v);

/**
 * @brief Convert quaternion to 3x3 rotation matrix (DCM)
 * @param q Unit quaternion
 * @param R Output 3x3 rotation matrix (row-major)
 */
void quat_to_rotation_matrix(Quaternion q, double R[3][3]);

/**
 * @brief Convert quaternion to Euler angles (ZYX convention)
 * @param q Unit quaternion
 * @param roll Output roll angle (rad)
 * @param pitch Output pitch angle (rad)
 * @param yaw Output yaw angle (rad)
 */
void quat_to_euler(Quaternion q, double* roll, double* pitch, double* yaw);

/**
 * @brief Create quaternion from small attitude error vector
 * @param error 3-element attitude error (rad)
 * @return Quaternion representing the error rotation
 */
Quaternion quat_from_error(Vector3 error);

/**
 * @brief Apply attitude error to quaternion
 * @param q Base quaternion
 * @param error Small attitude error vector (rad)
 * @return Updated quaternion
 */
Quaternion quat_apply_error(Quaternion q, Vector3 error);

/**
 * @brief Check if two quaternions are approximately equal
 * @note Considers q and -q as equal (same rotation)
 */
int quat_equals(Quaternion a, Quaternion b, double tolerance);

/**
 * @brief Compute skew-symmetric matrix from vector
 * @param v Input vector
 * @param S Output 3x3 skew-symmetric matrix
 */
void vec3_skew(Vector3 v, double S[3][3]);

#ifdef __cplusplus
}
#endif

#endif /* QUATERNION_H */
