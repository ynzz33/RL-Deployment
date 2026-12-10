#pragma once
#include <cstdint>

namespace direct::control {
struct LqrBenchProgramConfig {
    float length_low = 0.16f, length_high = 0.28f;
    float velocity_limit = 0.25f, yaw_rate_limit = 0.25f;
    int64_t pulse_ns = 1000000000;
    static constexpr int64_t maximum_pulse_ns = 3000000000LL;
};
}
