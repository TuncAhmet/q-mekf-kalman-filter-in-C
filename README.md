[![CMake CI](https://github.com/TuncAhmet/q-mekf-kalman-filter-in-C/actions/workflows/cmake-multi-platform.yml/badge.svg)](https://github.com/TuncAhmet/q-mekf-kalman-filter-in-C/actions/workflows/cmake-multi-platform.yml)

# Kalman Filter for 1U CubeSat ADCS

A C implementation of a **Multiplicative Extended Kalman Filter (MEKF)** for attitude determination using gyroscope and magnetometer sensors.

## Features

- **Quaternion-based attitude representation** - Avoids gimbal lock and singularities
- **6-state Kalman filter** - 3 attitude error angles + 3 gyroscope biases
- **Two-sensor fusion** - Gyroscope (prediction) + Magnetometer (update)
- **Embedded-friendly** - Pure C99, no dynamic allocation in filter core
- **Comprehensive testing** - Unit tests and integration tests using Unity framework


## Project Structure

```
kalman-filter/
├── include/           # Header files
│   ├── quaternion.h   # Quaternion operations
│   ├── vector3.h      # 3D vector operations
│   ├── matrix.h       # Matrix operations
│   ├── sensors.h      # Sensor data structures
│   └── kalman_filter.h # MEKF implementation
├── src/               # Source files
├── tests/             # Unit and integration tests
│   └── unity/         # Unity test framework
└── examples/          # Example applications
```

## Building

```bash
mkdir build && cd build
cmake ..
cmake --build .
```

## Running Tests

```bash
cd build
ctest --output-on-failure
```

## Algorithm Overview

### State Vector
- **Attitude quaternion** q: Body frame to inertial frame rotation
- **Gyroscope bias** b: Estimated sensor bias (rad/s)

### Prediction Step (using gyroscope)
1. Integrate quaternion using angular velocity: `q_k+1 = q_k ⊗ Δq(ω)`
2. Propagate error covariance: `P_k+1 = F * P_k * F' + Q`

### Update Step (using magnetometer)
1. Compute expected measurement: `h = R(q) * mag_reference`
2. Calculate innovation: `z = mag_measured - h`
3. Compute Kalman gain: `K = P * H' * (H * P * H' + R)^(-1)`
4. Update state: `δx = K * z`, then apply to quaternion and bias
5. Update covariance: `P = (I - K * H) * P`

## License

MIT License
