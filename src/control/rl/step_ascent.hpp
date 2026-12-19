#pragma once
#include "control/control_types.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace direct::control {
// 碰沿、双侧卸载后连续承重 100 ms 再交接。Complete 只代表触发回切。
class StepAscent {
public:
    enum Phase : unsigned { Approach, Impact, Climb, Settling, Complete, Rejected };
    struct Sample {
        int64_t ns;
        float command, left, right, force_l, force_r, pitch_rate, az, geometry;
        bool valid;
    };

    Phase phase = Approach;
    unsigned support_ticks = 0; // 已连续承重的完整策略周期数，供日志使用
    float rise = 0, travel = 0;
    void observe(const Sample& s, uint64_t tick) {
        if (phase == Complete || phase == Rejected)
            return;
        if (!s.valid || !finite_sample(s) ||
            (last_ns_ && (s.ns <= last_ns_ || s.ns - last_ns_ > 5*ms || tick != last_tick_+1))) {
            if (phase != Approach)
                reject();
            else
                *this = {};
            return;
        }
        const double dt = last_ns_ ? (s.ns-last_ns_)*1.e-9 : 0.;
        last_ns_ = s.ns;
        last_tick_ = tick;
        const bool loaded = s.force_l > 35.f && s.force_r > 35.f;
        const bool unloaded = s.force_l < 35.f && s.force_r < 35.f;
        if (phase == Approach) {
            // 比较约 60 ms 前的双轮接近速度和当前最低轮速，冲击还须有惯性证据。
            const auto old = history_[pos_];
            history_[pos_] = s;
            pos_ = (pos_ + 1) % history_.size();
            if (!old.ns || s.ns - old.ns < 45*ms || s.ns - old.ns > 90*ms ||
                old.command <= 0 || old.force_l <= 35.f || old.force_r <= 35.f ||
                std::min(old.left,old.right) < .5f ||
                std::min(old.left,old.right) - std::min(s.left,s.right) < .40f ||
                (std::abs(s.pitch_rate) < .8f && std::abs(s.az) < 5.f))
                return;
            phase = Impact;
            origin_ = old;
            impact_ns_ = s.ns;
            // 回放冲击前沿，避免漏掉检测成立前的加速度脉冲。
            int64_t prev = old.ns;
            for (unsigned i=0; i<history_.size(); ++i) {
                const auto& p = history_[(pos_+i)%history_.size()];
                integrate(p,(p.ns-prev)*1.e-9);
                prev = p.ns;
            }
        } else {
            integrate(s,dt);
        }
        // 距离和抬升只用于和旧日志对照，不参与 Walk 切换。
        if (loaded) {
            // 双侧承重时才积分，允许倒退抵消，防止空转直接累加为越沿。
            left_ += s.left*dt;
            right_ += s.right*dt;
            travel = float(std::min(left_,right_));
        }
        if (phase == Impact) {
            if (!unloaded) low_since_ = 0;
            else if (!low_since_) low_since_ = s.ns;
            if (low_since_ && s.ns-low_since_ >= 10*ms)
                phase = Climb;
            else if (s.ns-impact_ns_ > 600*ms)
                reject();
            return;
        }
        // 每个控制样本都检查两侧支撑力，不能漏掉两次策略请求之间的短时失载。
        if (!loaded) {
            phase = Climb;
            support_ticks = 0;
            return;
        }
        if (phase == Climb) {
            phase = Settling;
            loaded_since_ = s.ns;
        }
        const auto elapsed = s.ns - loaded_since_;
        support_ticks = unsigned(elapsed / (10 * ms));
        if (elapsed >= 100 * ms)
            phase = Complete;
    }

private:
    static constexpr int64_t ms=1000000;
    std::array<Sample,60> history_{};
    Sample origin_{};
    unsigned pos_=0;
    int64_t last_ns_=0, impact_ns_=0, low_since_=0, loaded_since_=0;
    uint64_t last_tick_=0;
    double velocity_=0, displacement_=0, left_=0, right_=0;

    void reject() {
        phase = Rejected;
        support_ticks = 0;
    }
    static bool finite_sample(const Sample& s) {
        return std::isfinite(s.left) && std::isfinite(s.right) && std::isfinite(s.force_l) &&
               std::isfinite(s.force_r) && std::isfinite(s.az) && std::isfinite(s.pitch_rate) &&
               std::isfinite(s.command);
    }
    void integrate(const Sample& s,double dt) {
        displacement_ += (velocity_+.5*s.az*dt)*dt;
        velocity_ += s.az*dt;
        // 短窗口首尾竖直速度近零的假设下去除常值偏置，再扣掉腿部伸缩。
        rise = float(displacement_ - .5*velocity_*(s.ns-origin_.ns)*1.e-9) - (s.geometry-origin_.geometry);
    }
};
}
