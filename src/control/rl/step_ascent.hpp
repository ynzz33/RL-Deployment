#pragma once
#include "control/control_types.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace direct::control {
// 仅识别首次碰沿。Impact 不代表已登上台面。
class StepAscent {
public:
    enum Phase : unsigned { Approach, Impact };
    struct Sample {
        int64_t ns;
        float command, left, right, force_l, force_r, pitch_rate, az, geometry;
        bool valid;
    };
    Phase phase = Approach;
    void observe(const Sample& s, uint64_t tick) {
        if (phase == Impact)
            return;
        if (!s.valid || !finite_sample(s) ||
            (last_ns_ && (s.ns <= last_ns_ || s.ns - last_ns_ > 5*ms || tick != last_tick_+1))) {
            *this = {};
            return;
        }
        last_ns_ = s.ns;
        last_tick_ = tick;
        // 约 60 ms 内双轮最低线速度骤降，同时有俯仰或垂向冲击。
        const auto old = history_[pos_];
        history_[pos_] = s;
        pos_ = (pos_ + 1) % history_.size();
        if (old.ns && s.ns-old.ns >= 45*ms && s.ns-old.ns <= 90*ms &&
            old.command > 0 && old.force_l > 35.f && old.force_r > 35.f &&
            std::min(old.left,old.right) >= .5f &&
            std::min(old.left,old.right) - std::min(s.left,s.right) >= .40f &&
            (std::abs(s.pitch_rate) >= .8f || std::abs(s.az) >= 5.f))
            phase = Impact;
    }

private:
    static constexpr int64_t ms=1000000;
    std::array<Sample,60> history_{};
    unsigned pos_=0;
    int64_t last_ns_=0;
    uint64_t last_tick_=0;
    static bool finite_sample(const Sample& s) {
        return std::isfinite(s.left) && std::isfinite(s.right) && std::isfinite(s.force_l) &&
               std::isfinite(s.force_r) && std::isfinite(s.az) && std::isfinite(s.pitch_rate) &&
               std::isfinite(s.command);
    }
};
}
