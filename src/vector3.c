/**
 * @file vector3.c
 * @brief 3D Vector operations implementation
 */

#include "vector3.h"
#include <math.h>

Vector3 vec3_create(double x, double y, double z)
{
    Vector3 v;
    v.x = x;
    v.y = y;
    v.z = z;
    return v;
}

Vector3 vec3_add(Vector3 a, Vector3 b)
{
    Vector3 result;
    result.x = a.x + b.x;
    result.y = a.y + b.y;
    result.z = a.z + b.z;
    return result;
}

Vector3 vec3_subtract(Vector3 a, Vector3 b)
{
    Vector3 result;
    result.x = a.x - b.x;
    result.y = a.y - b.y;
    result.z = a.z - b.z;
    return result;
}

Vector3 vec3_scale(Vector3 v, double s)
{
    Vector3 result;
    result.x = v.x * s;
    result.y = v.y * s;
    result.z = v.z * s;
    return result;
}

double vec3_dot(Vector3 a, Vector3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vector3 vec3_cross(Vector3 a, Vector3 b)
{
    Vector3 result;
    result.x = a.y * b.z - a.z * b.y;
    result.y = a.z * b.x - a.x * b.z;
    result.z = a.x * b.y - a.y * b.x;
    return result;
}

double vec3_norm(Vector3 v)
{
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

Vector3 vec3_normalize(Vector3 v)
{
    double n = vec3_norm(v);
    if (n < 1e-12) {
        return vec3_create(0.0, 0.0, 0.0);
    }
    return vec3_scale(v, 1.0 / n);
}

Vector3 vec3_negate(Vector3 v)
{
    return vec3_create(-v.x, -v.y, -v.z);
}

int vec3_equals(Vector3 a, Vector3 b, double tolerance)
{
    double dx = fabs(a.x - b.x);
    double dy = fabs(a.y - b.y);
    double dz = fabs(a.z - b.z);
    return (dx < tolerance) && (dy < tolerance) && (dz < tolerance);
}
