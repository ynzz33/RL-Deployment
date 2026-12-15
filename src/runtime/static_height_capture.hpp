#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <cmath>

namespace direct::control {
struct HeightCaptureState {
    bool active = false, transitioning = false, edge_ready = false, hold_ready = false;
    unsigned stage = 0;
    uint64_t advances = 0;
    float target_m = .18648f, command_m = .18648f;
    int64_t transition_begin_ns = 0, transition_end_ns = 0, hold_ns = 0;
};

// 仅采集入口使用：前推一次升一档，必须回中解锁；三秒斜坡，末档不循环。
class StaticHeightCapture {
public:
    static constexpr std::array<float, 5> heights{.18648f, .20f, .22f, .24f, .26f};

    void reset() {
        state_ = {};
        from_m_ = heights[0];
    }

    HeightCaptureState update(int64_t now, int stick, float initial_height) {
        if (!state_.active) {
            state_.active = true;
            state_.target_m = heights[0];
            state_.command_m = from_m_ = initial_height;
            state_.transition_begin_ns = now;
            state_.transition_end_ns =
                now + (std::abs(initial_height - heights[0]) > 1e-6f ? 3000000000LL : 0);
        }
        advance_time(now);
        if (std::abs(stick) <= 100)
            state_.edge_ready = true;
        if (stick >= 330 && state_.edge_ready) {
            state_.edge_ready = false;
            if (state_.stage + 1 < heights.size()) {
                from_m_ = state_.command_m;
                ++state_.stage;
                ++state_.advances;
                state_.target_m = heights[state_.stage];
                state_.transition_begin_ns = now;
                state_.transition_end_ns = now + 3000000000LL;
                advance_time(now);
            }
        }
        return state_;
    }

private:
    void advance_time(int64_t now) {
        state_.transitioning = now < state_.transition_end_ns;
        if (state_.transitioning) {
            float ratio = float(now - state_.transition_begin_ns) /
                          float(state_.transition_end_ns - state_.transition_begin_ns);
            state_.command_m = from_m_ + (state_.target_m - from_m_) * std::clamp(ratio, 0.f, 1.f);
            state_.hold_ns = 0;
        } else {
            state_.command_m = state_.target_m;
            state_.hold_ns = std::max<int64_t>(0, now - state_.transition_end_ns);
        }
        state_.hold_ready = state_.hold_ns >= 22000000000LL;
    }

    HeightCaptureState state_{};
    float from_m_ = heights[0];
};
}
