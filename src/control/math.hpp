#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include "robot/config/chassis_config.hpp"

namespace direct::control {
template <std::size_t N> bool finite(const std::array<float, N>& values) {
    return std::all_of(values.begin(), values.end(), [](float v) {
        return std::isfinite(v);
    });
}

inline float clip(float value, float limit) {
    return std::clamp(value, -limit, limit);
}

inline float wrap(float angle) {
    return std::remainder(angle, 2 * pi);
}

class LowPass {
public:
    void reset() {
        value_ = 0;
    }

    float update(float input, float alpha) {
        value_ += alpha * (input - value_);
        return value_;
    }

private:
    float value_ = 0;
};
}
