/**
 * @file sensors.c
 * @brief Sensor models implementation
 */

#include "sensors.h"
#include <math.h>

void gyro_init(GyroData* gyro, double noise_std, double bias_std)
{
    gyro->measurement = vec3_create(0.0, 0.0, 0.0);
    gyro->bias = vec3_create(0.0, 0.0, 0.0);
    gyro->noise_std = noise_std;
    gyro->bias_std = bias_std;
}

void gyro_set_measurement(GyroData* gyro, double wx, double wy, double wz)
{
    gyro->measurement = vec3_create(wx, wy, wz);
}

Vector3 gyro_get_corrected(const GyroData* gyro)
{
    return vec3_subtract(gyro->measurement, gyro->bias);
}

void gyro_update_bias(GyroData* gyro, Vector3 bias_update)
{
    gyro->bias = vec3_add(gyro->bias, bias_update);
}

void mag_init(MagData* mag, double noise_std, 
              double ref_x, double ref_y, double ref_z)
{
    mag->measurement = vec3_create(0.0, 0.0, 0.0);
    mag->reference = vec3_create(ref_x, ref_y, ref_z);
    mag->noise_std = noise_std;
}

void mag_set_measurement(MagData* mag, double mx, double my, double mz)
{
    mag->measurement = vec3_create(mx, my, mz);
}

Vector3 mag_get_normalized(const MagData* mag)
{
    return vec3_normalize(mag->measurement);
}

Vector3 mag_get_reference_normalized(const MagData* mag)
{
    return vec3_normalize(mag->reference);
}
