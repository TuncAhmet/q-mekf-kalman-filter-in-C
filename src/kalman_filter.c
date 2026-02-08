/**
 * @file kalman_filter.c
 * @brief Multiplicative Extended Kalman Filter implementation
 */

#include "kalman_filter.h"
#include "matrix.h"
#include <math.h>
#include <string.h>

/**
 * @brief Build state transition matrix F (6x6)
 * F = [I - [omega]x*dt,  -I*dt]
 *     [0,                 I   ]
 */
static void build_F_matrix(const Vector3* omega, double dt, double F[6][6])
{
    double skew[3][3];
    vec3_skew(*omega, skew);
    
    mat6x6_identity(F);
    
    /* Upper-left 3x3: I - [omega]x * dt */
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            F[i][j] -= skew[i][j] * dt;
        }
    }
    
    /* Upper-right 3x3: -I * dt */
    F[0][3] = -dt;
    F[1][4] = -dt;
    F[2][5] = -dt;
    
    /* Lower-left 3x3: 0 (already zero from identity) */
    /* Lower-right 3x3: I (already identity) */
}

/**
 * @brief Build measurement matrix H (3x6)
 * H = [-[h]x, 0_3x3]
 * where h is the expected measurement in body frame
 */
static void build_H_matrix(const Vector3* h, double H[3][6])
{
    double skew[3][3];
    vec3_skew(*h, skew);
    
    memset(H, 0, 3 * 6 * sizeof(double));
    
    /* H = [-skew(h), 0] */
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            H[i][j] = -skew[i][j];
        }
    }
}

int kf_init(KalmanState* kf, const KalmanConfig* config)
{
    return kf_init_with_attitude(kf, config, quat_identity());
}

int kf_init_with_attitude(KalmanState* kf, const KalmanConfig* config, Quaternion q0)
{
    if (kf == NULL || config == NULL) {
        return -1;
    }
    
    /* Initialize attitude */
    kf->q = quat_normalize(q0);
    kf->gyro_bias = vec3_create(0.0, 0.0, 0.0);
    kf->dt = config->dt;
    
    /* Initialize error covariance P */
    mat6x6_zero(kf->P);
    double att_var = config->initial_attitude_std * config->initial_attitude_std;
    double bias_var = config->initial_bias_std * config->initial_bias_std;
    
    kf->P[0][0] = att_var;
    kf->P[1][1] = att_var;
    kf->P[2][2] = att_var;
    kf->P[3][3] = bias_var;
    kf->P[4][4] = bias_var;
    kf->P[5][5] = bias_var;
    
    /* Initialize process noise covariance Q */
    mat6x6_zero(kf->Q);
    double gyro_var = config->gyro_noise_std * config->gyro_noise_std;
    double bias_walk_var = config->gyro_bias_std * config->gyro_bias_std;
    
    /* Q for attitude: gyro noise * dt^2 */
    double q_att = gyro_var * kf->dt * kf->dt;
    kf->Q[0][0] = q_att;
    kf->Q[1][1] = q_att;
    kf->Q[2][2] = q_att;
    
    /* Q for bias: bias random walk * dt */
    double q_bias = bias_walk_var * kf->dt;
    kf->Q[3][3] = q_bias;
    kf->Q[4][4] = q_bias;
    kf->Q[5][5] = q_bias;
    
    /* Initialize measurement noise covariance R */
    mat3x3_zero(kf->R);
    double mag_var = config->mag_noise_std * config->mag_noise_std;
    kf->R[0][0] = mag_var;
    kf->R[1][1] = mag_var;
    kf->R[2][2] = mag_var;
    
    return 0;
}

void kf_predict(KalmanState* kf, const GyroData* gyro)
{
    /* Get bias-corrected angular velocity */
    Vector3 omega = vec3_subtract(gyro->measurement, kf->gyro_bias);
    
    /* Propagate quaternion: q = q * quat_from_omega(omega, dt) */
    Quaternion dq = quat_from_omega(omega, kf->dt);
    kf->q = quat_multiply(kf->q, dq);
    kf->q = quat_normalize(kf->q);
    
    /* Build state transition matrix */
    double F[6][6];
    build_F_matrix(&omega, kf->dt, F);
    
    /* Propagate covariance: P = F * P * F^T + Q */
    double FT[6][6];
    double FP[6][6];
    double FPFT[6][6];
    
    mat6x6_transpose(F, FT);
    mat6x6_multiply(F, kf->P, FP);
    mat6x6_multiply(FP, FT, FPFT);
    mat6x6_add(FPFT, kf->Q, kf->P);
}

void kf_update_mag(KalmanState* kf, const MagData* mag)
{
    /* Get normalized measurements */
    Vector3 mag_meas = mag_get_normalized(mag);
    Vector3 mag_ref = mag_get_reference_normalized(mag);
    
    /* Expected measurement in body frame: h = R(q)^T * r */
    /* R(q) rotates from body to inertial, so R^T rotates inertial to body */
    Quaternion q_conj = quat_conjugate(kf->q);
    Vector3 h = quat_rotate_vector(q_conj, mag_ref);
    
    /* Innovation (measurement residual) */
    Vector3 innovation = vec3_subtract(mag_meas, h);
    double z[3] = {innovation.x, innovation.y, innovation.z};
    
    /* Build measurement matrix H (3x6) */
    double H[3][6];
    build_H_matrix(&h, H);
    
    /* Compute S = H * P * H^T + R */
    double HT[6][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 6; j++) {
            HT[j][i] = H[i][j];
        }
    }
    
    double PHT[6][3];
    mat6x6_mul_6x3(kf->P, HT, PHT);
    
    double S[3][3];
    mat3x6_mul_6x3(H, PHT, S);
    mat3x3_add(S, kf->R, S);
    
    /* Compute Kalman gain K = P * H^T * S^(-1) */
    double S_inv[3][3];
    if (!mat3x3_inverse(S, S_inv)) {
        /* S is singular, skip update */
        return;
    }
    
    double K[6][3];
    /* K = PHT * S_inv */
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 3; j++) {
            K[i][j] = 0.0;
            for (int k = 0; k < 3; k++) {
                K[i][j] += PHT[i][k] * S_inv[k][j];
            }
        }
    }
    
    /* Compute state correction: dx = K * z */
    double dx[6];
    mat6x3_mul_vec(K, z, dx);
    
    /* Apply attitude correction */
    Vector3 att_error = vec3_create(dx[0], dx[1], dx[2]);
    kf->q = quat_apply_error(kf->q, att_error);
    
    /* Apply bias correction */
    Vector3 bias_correction = vec3_create(dx[3], dx[4], dx[5]);
    kf->gyro_bias = vec3_add(kf->gyro_bias, bias_correction);
    
    /* Update covariance: P = (I - K*H) * P */
    /* Joseph form for numerical stability: P = (I - KH) * P * (I - KH)^T + K * R * K^T */
    /* Simplified form: P = (I - KH) * P */
    double I_KH[6][6];
    mat6x6_identity(I_KH);
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            for (int k = 0; k < 3; k++) {
                I_KH[i][j] -= K[i][k] * H[k][j];
            }
        }
    }
    
    double P_new[6][6];
    mat6x6_multiply(I_KH, kf->P, P_new);
    mat6x6_copy(P_new, kf->P);
}

Quaternion kf_get_quaternion(const KalmanState* kf)
{
    return kf->q;
}

void kf_get_euler(const KalmanState* kf, double* roll, double* pitch, double* yaw)
{
    quat_to_euler(kf->q, roll, pitch, yaw);
}

Vector3 kf_get_gyro_bias(const KalmanState* kf)
{
    return kf->gyro_bias;
}

void kf_get_attitude_covariance(const KalmanState* kf, double cov[3][3])
{
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            cov[i][j] = kf->P[i][j];
        }
    }
}

void kf_get_bias_covariance(const KalmanState* kf, double cov[3][3])
{
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            cov[i][j] = kf->P[i + 3][j + 3];
        }
    }
}

void kf_reset(KalmanState* kf, Quaternion q0)
{
    kf->q = quat_normalize(q0);
    kf->gyro_bias = vec3_create(0.0, 0.0, 0.0);
    
    /* Reset covariance to initial values (keep Q and R) */
    /* User should call kf_init again if different initial uncertainties needed */
}

void kf_set_dt(KalmanState* kf, double dt)
{
    double ratio = dt / kf->dt;
    kf->dt = dt;
    
    /* Scale Q accordingly */
    /* Q_att scales with dt^2, Q_bias scales with dt */
    for (int i = 0; i < 3; i++) {
        kf->Q[i][i] *= ratio * ratio;
    }
    for (int i = 3; i < 6; i++) {
        kf->Q[i][i] *= ratio;
    }
}
