/**
 * @file test_vector3.c
 * @brief Unit tests for Vector3 operations
 */

#include "unity.h"
#include "vector3.h"
#include <math.h>

void setUp(void) {}
void tearDown(void) {}

void test_vec3_create(void)
{
    Vector3 v = vec3_create(1.0, 2.0, 3.0);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, v.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 2.0, v.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 3.0, v.z);
}

void test_vec3_add(void)
{
    Vector3 a = vec3_create(1.0, 2.0, 3.0);
    Vector3 b = vec3_create(4.0, 5.0, 6.0);
    Vector3 c = vec3_add(a, b);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 5.0, c.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 7.0, c.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 9.0, c.z);
}

void test_vec3_subtract(void)
{
    Vector3 a = vec3_create(4.0, 5.0, 6.0);
    Vector3 b = vec3_create(1.0, 2.0, 3.0);
    Vector3 c = vec3_subtract(a, b);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 3.0, c.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 3.0, c.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 3.0, c.z);
}

void test_vec3_scale(void)
{
    Vector3 v = vec3_create(1.0, 2.0, 3.0);
    Vector3 scaled = vec3_scale(v, 2.0);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 2.0, scaled.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 4.0, scaled.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 6.0, scaled.z);
}

void test_vec3_dot(void)
{
    Vector3 a = vec3_create(1.0, 2.0, 3.0);
    Vector3 b = vec3_create(4.0, 5.0, 6.0);
    double dot = vec3_dot(a, b);
    
    /* 1*4 + 2*5 + 3*6 = 4 + 10 + 18 = 32 */
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 32.0, dot);
}

void test_vec3_cross(void)
{
    Vector3 x = vec3_create(1.0, 0.0, 0.0);
    Vector3 y = vec3_create(0.0, 1.0, 0.0);
    Vector3 z = vec3_cross(x, y);
    
    /* x cross y = z */
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, z.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, z.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, z.z);
}

void test_vec3_cross_general(void)
{
    Vector3 a = vec3_create(1.0, 2.0, 3.0);
    Vector3 b = vec3_create(4.0, 5.0, 6.0);
    Vector3 c = vec3_cross(a, b);
    
    /* c = (2*6-3*5, 3*4-1*6, 1*5-2*4) = (-3, 6, -3) */
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, -3.0, c.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 6.0, c.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, -3.0, c.z);
}

void test_vec3_norm(void)
{
    Vector3 v = vec3_create(3.0, 4.0, 0.0);
    double n = vec3_norm(v);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 5.0, n);
}

void test_vec3_normalize(void)
{
    Vector3 v = vec3_create(3.0, 4.0, 0.0);
    Vector3 n = vec3_normalize(v);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.6, n.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.8, n.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, n.z);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 1.0, vec3_norm(n));
}

void test_vec3_normalize_zero(void)
{
    Vector3 v = vec3_create(0.0, 0.0, 0.0);
    Vector3 n = vec3_normalize(v);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, n.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, n.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 0.0, n.z);
}

void test_vec3_negate(void)
{
    Vector3 v = vec3_create(1.0, -2.0, 3.0);
    Vector3 n = vec3_negate(v);
    
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, -1.0, n.x);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, 2.0, n.y);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, -3.0, n.z);
}

void test_vec3_equals(void)
{
    Vector3 a = vec3_create(1.0, 2.0, 3.0);
    Vector3 b = vec3_create(1.0, 2.0, 3.0);
    Vector3 c = vec3_create(1.1, 2.0, 3.0);
    
    TEST_ASSERT_TRUE(vec3_equals(a, b, 1e-10));
    TEST_ASSERT_FALSE(vec3_equals(a, c, 1e-10));
    TEST_ASSERT_TRUE(vec3_equals(a, c, 0.2));
}

int main(void)
{
    UNITY_BEGIN();
    
    RUN_TEST(test_vec3_create);
    RUN_TEST(test_vec3_add);
    RUN_TEST(test_vec3_subtract);
    RUN_TEST(test_vec3_scale);
    RUN_TEST(test_vec3_dot);
    RUN_TEST(test_vec3_cross);
    RUN_TEST(test_vec3_cross_general);
    RUN_TEST(test_vec3_norm);
    RUN_TEST(test_vec3_normalize);
    RUN_TEST(test_vec3_normalize_zero);
    RUN_TEST(test_vec3_negate);
    RUN_TEST(test_vec3_equals);
    
    return UNITY_END();
}
