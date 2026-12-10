#pragma once
#include "control/control_types.hpp"
#include "robot/config/lqr_bench_program.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace direct::control {
enum class LqrBenchPhase : uint32_t {
    Stand = 0,
    Raise,
    HighHold,
    ReturnHigh,
    Lower,
    LowHold,
    ReturnLow,
    Forward,
    Backward,
    Left,
    Right
};

struct LqrBenchSetpoint {
    float velocity = 0, yaw_rate = 0, length = 0;
    bool height_command = false;
    LqrBenchPhase phase = LqrBenchPhase::Stand;
};

inline void validate_lqr_bench_program(const LqrBenchProgramConfig& p, const ChassisConfig& cfg, float base) {
    if (!std::isfinite(base) || !std::isfinite(p.length_low) || !std::isfinite(p.length_high) ||
        !std::isfinite(p.velocity_limit) || !std::isfinite(p.yaw_rate_limit) ||
        p.length_low < cfg.min_leg_length || p.length_high > cfg.max_leg_length || p.length_low > base ||
        p.length_high < base || p.velocity_limit < 0 || p.yaw_rate_limit < 0 || p.pulse_ns <= 0 ||
        p.pulse_ns > p.maximum_pulse_ns)
        throw std::invalid_argument("Invalid bounded LQR motion program");
}

inline LqrBenchSetpoint lqr_bench_setpoint(
    int64_t elapsed, const ChassisConfig& cfg, const LqrBenchProgramConfig& p, float base, bool normal) {
    // 按 elapsed（ns）和程序阶段生成速度、转向与高度目标；非正常姿态使用原回退目标。
    LqrBenchSetpoint out;
    out.length = base;
    if (!normal || elapsed < 0 || elapsed >= 300000000000LL)
        return out;
    const double t = double(elapsed) / 1e9;
    const auto ramp = [](double x) {
        x = std::clamp(x, 0.0, 1.0);
        return float(x * x * (3 - 2 * x));
    };
    const auto height = [&](float from, float to, double begin, LqrBenchPhase phase) {
        out.length = from + (to - from) * ramp((t - begin) / 10);
        out.height_command = true;
        out.phase = phase;
    };
    if (t >= 30 && t < 40)
        height(base, p.length_high, 30, LqrBenchPhase::Raise);
    else if (t >= 40 && t < 50) {
        out.length = p.length_high;
        out.height_command = true;
        out.phase = LqrBenchPhase::HighHold;
    } else if (t >= 50 && t < 60)
        height(p.length_high, base, 50, LqrBenchPhase::ReturnHigh);
    else if (t >= 60 && t < 70)
        height(base, p.length_low, 60, LqrBenchPhase::Lower);
    else if (t >= 70 && t < 80) {
        out.length = p.length_low;
        out.height_command = true;
        out.phase = LqrBenchPhase::LowHold;
    } else if (t >= 80 && t < 90)
        height(p.length_low, base, 80, LqrBenchPhase::ReturnLow);
    else if (t >= 180 && t < 190)
        height(base, p.length_high, 180, LqrBenchPhase::Raise);
    else if (t >= 190 && t < 200)
        height(p.length_high, base, 190, LqrBenchPhase::ReturnHigh);
    else if (t >= 200 && t < 210)
        height(base, p.length_low, 200, LqrBenchPhase::Lower);
    else if (t >= 210 && t < 220)
        height(p.length_low, base, 210, LqrBenchPhase::ReturnLow);

    struct Pulse {
        double begin;
        LqrBenchPhase phase;
    };

    constexpr Pulse pulses[] = {{120, LqrBenchPhase::Forward},
                                {125, LqrBenchPhase::Backward},
                                {130, LqrBenchPhase::Left},
                                {135, LqrBenchPhase::Right},
                                {225, LqrBenchPhase::Forward},
                                {235, LqrBenchPhase::Backward},
                                {245, LqrBenchPhase::Left},
                                {255, LqrBenchPhase::Right}};
    for (const auto& pulse : pulses) {
        const auto begin = int64_t(pulse.begin * 1e9);
        if (elapsed >= begin && elapsed < begin + p.pulse_ns) {
            const double s = std::sin(double(elapsed - begin) / double(p.pulse_ns) * double(pi));
            const float weight = float(s * s);
            out.phase = pulse.phase;
            if (pulse.phase == LqrBenchPhase::Forward)
                out.velocity = std::min(p.velocity_limit, cfg.rc.vel_max / 7.0f) * weight;
            if (pulse.phase == LqrBenchPhase::Backward)
                out.velocity = -std::min(p.velocity_limit, cfg.rc.vel_max_rev / 7.0f) * weight;
            if (pulse.phase == LqrBenchPhase::Left)
                out.yaw_rate = std::min(p.yaw_rate_limit, cfg.rc.yaw_max / 7.0f) * weight;
            if (pulse.phase == LqrBenchPhase::Right)
                out.yaw_rate = -std::min(p.yaw_rate_limit, cfg.rc.yaw_max / 7.0f) * weight;
        }
    }
    return out;
}
}
