/**
 * @file quaternion.c
 * @brief Quaternion operations implementation
 */

#include "quaternion.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

Quaternion quat_identity(void)
{
    Quaternion q;
    q.w = 1.0;
    q.x = 0.0;
    q.y = 0.0;
    q.z = 0.0;
    return q;
}

Quaternion quat_create(double w, double x, double y, double z)
{
    Quaternion q;
    q.w = w;
    q.x = x;
    q.y = y;
    q.z = z;
    return q;
}

Quaternion quat_from_axis_angle(Vector3 axis, double angle)
{
    Quaternion q;
    double half_angle = angle * 0.5;
    double s = sin(half_angle);
    Vector3 n = vec3_normalize(axis);
    
    q.w = cos(half_angle);
    q.x = n.x * s;
    q.y = n.y * s;
    q.z = n.z * s;
    
    return q;
}

Quaternion quat_from_omega(Vector3 omega, double dt)
{
    /* Small angle approximation for quaternion from angular velocity */
    double theta = vec3_norm(omega) * dt;
    
    if (theta < 1e-10) {
        /* Very small rotation, use first-order approximation */
        Quaternion q;
        q.w = 1.0;
        q.x = omega.x * dt * 0.5;
        q.y = omega.y * dt * 0.5;
        q.z = omega.z * dt * 0.5;
        return quat_normalize(q);
    }
    
    /* Use axis-angle representation */
    Vector3 axis = vec3_normalize(omega);
    return quat_from_axis_angle(axis, theta);
}

Quaternion quat_multiply(Quaternion p, Quaternion q)
{
    Quaternion result;
    
    /* Hamilton product */
    result.w = p.w * q.w - p.x * q.x - p.y * q.y - p.z * q.z;
    result.x = p.w * q.x + p.x * q.w + p.y * q.z - p.z * q.y;
    result.y = p.w * q.y - p.x * q.z + p.y * q.w + p.z * q.x;
    result.z = p.w * q.z + p.x * q.y - p.y * q.x + p.z * q.w;
    
    return result;
}

Quaternion quat_conjugate(Quaternion q)
{
    Quaternion result;
    result.w = q.w;
    result.x = -q.x;
    result.y = -q.y;
    result.z = -q.z;
    return result;
}

double quat_norm(Quaternion q)
{
    return sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

Quaternion quat_normalize(Quaternion q)
{
    double n = quat_norm(q);
    if (n < 1e-12) {
        return quat_identity();
    }
    
    Quaternion result;
    double inv_n = 1.0 / n;
    result.w = q.w * inv_n;
    result.x = q.x * inv_n;
    result.y = q.y * inv_n;
    result.z = q.z * inv_n;
    
    return result;
}

Vector3 quat_rotate_vector(Quaternion q, Vector3 v)
{
    /* v' = q * v * q^(-1) */
    /* Using the formula: v' = v + 2*w*(q_v x v) + 2*(q_v x (q_v x v)) */
    /* where q = [w, q_v] */
    
    Vector3 qv = vec3_create(q.x, q.y, q.z);
    Vector3 t = vec3_scale(vec3_cross(qv, v), 2.0);
    Vector3 result = vec3_add(v, vec3_scale(t, q.w));
    result = vec3_add(result, vec3_cross(qv, t));
    
    return result;
}

void quat_to_rotation_matrix(Quaternion q, double R[3][3])
{
    /* Quaternion to DCM (Direction Cosine Matrix) */
    double w = q.w, x = q.x, y = q.y, z = q.z;
    
    double xx = x * x, yy = y * y, zz = z * z;
    double xy = x * y, xz = x * z, yz = y * z;
    double wx = w * x, wy = w * y, wz = w * z;
    
    R[0][0] = 1.0 - 2.0 * (yy + zz);
    R[0][1] = 2.0 * (xy - wz);
    R[0][2] = 2.0 * (xz + wy);
    
    R[1][0] = 2.0 * (xy + wz);
    R[1][1] = 1.0 - 2.0 * (xx + zz);
    R[1][2] = 2.0 * (yz - wx);
    
    R[2][0] = 2.0 * (xz - wy);
    R[2][1] = 2.0 * (yz + wx);
    R[2][2] = 1.0 - 2.0 * (xx + yy);
}

void quat_to_euler(Quaternion q, double* roll, double* pitch, double* yaw)
{
    /* ZYX Euler angles (Tait-Bryan) */
    double w = q.w, x = q.x, y = q.y, z = q.z;
    
    /* Roll (x-axis rotation) */
    double sinr_cosp = 2.0 * (w * x + y * z);
    double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    *roll = atan2(sinr_cosp, cosr_cosp);
    
    /* Pitch (y-axis rotation) */
    double sinp = 2.0 * (w * y - z * x);
    if (fabs(sinp) >= 1.0) {
        *pitch = copysign(M_PI / 2.0, sinp);  /* Use 90 degrees if out of range */
    } else {
        *pitch = asin(sinp);
    }
    
    /* Yaw (z-axis rotation) */
    double siny_cosp = 2.0 * (w * z + x * y);
    double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    *yaw = atan2(siny_cosp, cosy_cosp);
}

Quaternion quat_from_error(Vector3 error)
{
    /* Create quaternion from small attitude error vector */
    /* Using first-order approximation: q ≈ [1, error/2] */
    double angle = vec3_norm(error);
    
    if (angle < 1e-10) {
        return quat_identity();
    }
    
    Vector3 axis = vec3_normalize(error);
    return quat_from_axis_angle(axis, angle);
}

Quaternion quat_apply_error(Quaternion q, Vector3 error)
{
    /* Apply small attitude error to quaternion */
    Quaternion dq = quat_from_error(error);
    Quaternion result = quat_multiply(q, dq);
    return quat_normalize(result);
}

int quat_equals(Quaternion a, Quaternion b, double tolerance)
{
    /* Check if quaternions represent the same rotation (q and -q are equal) */
    double diff_pos = fabs(a.w - b.w) + fabs(a.x - b.x) + 
                      fabs(a.y - b.y) + fabs(a.z - b.z);
    double diff_neg = fabs(a.w + b.w) + fabs(a.x + b.x) + 
                      fabs(a.y + b.y) + fabs(a.z + b.z);
    
    return (diff_pos < tolerance) || (diff_neg < tolerance);
}

void vec3_skew(Vector3 v, double S[3][3])
{
    /* Skew-symmetric matrix from vector */
    S[0][0] = 0.0;    S[0][1] = -v.z;   S[0][2] = v.y;
    S[1][0] = v.z;    S[1][1] = 0.0;    S[1][2] = -v.x;
    S[2][0] = -v.y;   S[2][1] = v.x;    S[2][2] = 0.0;
}
