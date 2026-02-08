cmake_minimum_required(VERSION 3.14)
project(kalman_filter C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Compiler warnings
if(MSVC)
    add_compile_options(/W4)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Math library - needed on Unix but not Windows
if(UNIX)
    set(MATH_LIB m)
else()
    set(MATH_LIB "")
endif()

# Include directories
include_directories(${CMAKE_SOURCE_DIR}/include)

# Core library sources
set(LIB_SOURCES
    src/quaternion.c
    src/vector3.c
    src/matrix.c
    src/sensors.c
    src/kalman_filter.c
)

# Create static library
add_library(kalman_filter_lib STATIC ${LIB_SOURCES})

# Unity test framework
add_library(unity STATIC tests/unity/unity.c)
target_include_directories(unity PUBLIC tests/unity)

# Enable testing
enable_testing()

# Unit tests
add_executable(test_quaternion tests/test_quaternion.c)
target_link_libraries(test_quaternion kalman_filter_lib unity ${MATH_LIB})
add_test(NAME test_quaternion COMMAND test_quaternion)

add_executable(test_vector3 tests/test_vector3.c)
target_link_libraries(test_vector3 kalman_filter_lib unity ${MATH_LIB})
add_test(NAME test_vector3 COMMAND test_vector3)

add_executable(test_matrix tests/test_matrix.c)
target_link_libraries(test_matrix kalman_filter_lib unity ${MATH_LIB})
add_test(NAME test_matrix COMMAND test_matrix)

add_executable(test_sensors tests/test_sensors.c)
target_link_libraries(test_sensors kalman_filter_lib unity ${MATH_LIB})
add_test(NAME test_sensors COMMAND test_sensors)

add_executable(test_kalman_filter tests/test_kalman_filter.c)
target_link_libraries(test_kalman_filter kalman_filter_lib unity ${MATH_LIB})
add_test(NAME test_kalman_filter COMMAND test_kalman_filter)

# Integration tests
add_executable(test_integration tests/test_integration.c)
target_link_libraries(test_integration kalman_filter_lib unity ${MATH_LIB})
add_test(NAME test_integration COMMAND test_integration)

# Example application
add_executable(kalman_example examples/main.c)
target_link_libraries(kalman_example kalman_filter_lib ${MATH_LIB})
