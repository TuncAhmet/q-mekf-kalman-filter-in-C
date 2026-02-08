/**
 * @file vector3.h
 * @brief 3D Vector operations for attitude determination
 */

#ifndef VECTOR3_H
#define VECTOR3_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 3D vector structure
 */
typedef struct {
    double x;
    double y;
    double z;
} Vector3;

/**
 * @brief Create a vector from components
 */
Vector3 vec3_create(double x, double y, double z);

/**
 * @brief Add two vectors: result = a + b
 */
Vector3 vec3_add(Vector3 a, Vector3 b);

/**
 * @brief Subtract two vectors: result = a - b
 */
Vector3 vec3_subtract(Vector3 a, Vector3 b);

/**
 * @brief Scale vector by scalar: result = s * v
 */
Vector3 vec3_scale(Vector3 v, double s);

/**
 * @brief Dot product of two vectors
 */
double vec3_dot(Vector3 a, Vector3 b);

/**
 * @brief Cross product of two vectors: result = a x b
 */
Vector3 vec3_cross(Vector3 a, Vector3 b);

/**
 * @brief Euclidean norm of vector
 */
double vec3_norm(Vector3 v);

/**
 * @brief Normalize vector to unit length
 * @note Returns zero vector if input has zero norm
 */
Vector3 vec3_normalize(Vector3 v);

/**
 * @brief Negate vector: result = -v
 */
Vector3 vec3_negate(Vector3 v);

/**
 * @brief Check if two vectors are approximately equal
 */
int vec3_equals(Vector3 a, Vector3 b, double tolerance);

#ifdef __cplusplus
}
#endif

#endif /* VECTOR3_H */
