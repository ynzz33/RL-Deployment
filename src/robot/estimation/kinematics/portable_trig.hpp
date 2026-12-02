#pragma once
#include <cmath>
#include <cstdint>
// CMSIS-DSP scalar declarations used by the preserved lookup implementation.
// No MCU registers, HAL or architecture-specific intrinsics are required.
using float32_t = float;
constexpr unsigned FAST_MATH_TABLE_SIZE = 512;
constexpr int ARM_MATH_SUCCESS = 0;
extern const float32_t sinTable_f32[FAST_MATH_TABLE_SIZE + 1];
float32_t arm_sin_f32(float32_t angle);
float32_t arm_cos_f32(float32_t angle);
inline int arm_sqrt_f32(float32_t value, float32_t* result) {
    if (value >= 0.0f) { *result = std::sqrt(value); return 0; }
    *result = 0.0f;
    return -1;
}
