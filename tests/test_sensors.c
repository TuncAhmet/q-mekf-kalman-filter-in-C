/**
 * @file test_sensors.c
 * @brief Unit tests for sensor models
 */

#include "unity.h"
#include "sensors.h"
#include <math.h>

void setUp(void) {}
void tearDown(void) {}

void test_gyro_init(void)
{
    GyroData gyro;
    gyro_init(&gyro, 0.01, 0.001);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, gyro.measurement.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, gyro.measurement.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, gyro.measurement.z);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, gyro.bias.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, gyro.bias.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, gyro.bias.z);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.01, gyro.noise_std);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.001, gyro.bias_std);
}

void test_gyro_set_measurement(void)
{
    GyroData gyro;
    gyro_init(&gyro, 0.01, 0.001);
    gyro_set_measurement(&gyro, 0.1, 0.2, 0.3);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.1, gyro.measurement.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.2, gyro.measurement.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.3, gyro.measurement.z);
}

void test_gyro_get_corrected(void)
{
    GyroData gyro;
    gyro_init(&gyro, 0.01, 0.001);
    gyro_set_measurement(&gyro, 0.1, 0.2, 0.3);
    gyro.bias = vec3_create(0.01, 0.02, 0.03);
    
    Vector3 corrected = gyro_get_corrected(&gyro);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.09, corrected.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.18, corrected.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.27, corrected.z);
}

void test_gyro_update_bias(void)
{
    GyroData gyro;
    gyro_init(&gyro, 0.01, 0.001);
    gyro.bias = vec3_create(0.01, 0.02, 0.03);
    
    Vector3 update = vec3_create(0.001, 0.002, 0.003);
    gyro_update_bias(&gyro, update);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.011, gyro.bias.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.022, gyro.bias.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.033, gyro.bias.z);
}

void test_mag_init(void)
{
    MagData mag;
    mag_init(&mag, 0.05, 0.2, 0.0, 0.4);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, mag.measurement.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, mag.measurement.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, mag.measurement.z);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.2, mag.reference.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, mag.reference.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.4, mag.reference.z);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.05, mag.noise_std);
}

void test_mag_set_measurement(void)
{
    MagData mag;
    mag_init(&mag, 0.05, 0.2, 0.0, 0.4);
    mag_set_measurement(&mag, 0.1, 0.2, 0.3);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.1, mag.measurement.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.2, mag.measurement.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.3, mag.measurement.z);
}

void test_mag_get_normalized(void)
{
    MagData mag;
    mag_init(&mag, 0.05, 0.2, 0.0, 0.4);
    mag_set_measurement(&mag, 3.0, 4.0, 0.0);
    
    Vector3 normalized = mag_get_normalized(&mag);
    double norm = vec3_norm(normalized);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, norm);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.6, normalized.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.8, normalized.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, normalized.z);
}

void test_mag_get_reference_normalized(void)
{
    MagData mag;
    mag_init(&mag, 0.05, 3.0, 0.0, 4.0);
    
    Vector3 ref = mag_get_reference_normalized(&mag);
    double norm = vec3_norm(ref);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, norm);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.6, ref.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, ref.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.8, ref.z);
}

int main(void)
{
    UNITY_BEGIN();
    
    RUN_TEST(test_gyro_init);
    RUN_TEST(test_gyro_set_measurement);
    RUN_TEST(test_gyro_get_corrected);
    RUN_TEST(test_gyro_update_bias);
    RUN_TEST(test_mag_init);
    RUN_TEST(test_mag_set_measurement);
    RUN_TEST(test_mag_get_normalized);
    RUN_TEST(test_mag_get_reference_normalized);
    
    return UNITY_END();
}
