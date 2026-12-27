#pragma once
#include "lqr14_shadow.hpp"
#include <algorithm>
#include <cmath>

namespace direct::control::lqr14 {
// 每次连续接地平衡单独持有。位置 m、融合车速 m/s，周期与 J1 表一致。
class Longitudinal {
public:
    void reset() noexcept {
        *this = {};
    }

    // 使用本拍两路原始指令。制动距离不记入驻车误差，锁定当拍就是相对零点。
    void prepare(Input& in) noexcept {
        in.target[0] = 0.;
        in.x[0] = 0.;
        in.velocityWeight = 1.;
        in.phase = Phase::Hold;
        if (in.speed != 0. || in.yawRate != 0.) {
            in.phase = Phase::Drive;
            reset();
            driven_ = true;
            return;
        }

        const double speed = std::abs(in.x[1]);
        if (driven_) {
            // 只给速度误差列增加少量阻尼。参考速度始终为零，增量随实际速度过零。
            // 取参考车的 0.9 m/s 窗口和每毫秒 0.01 m/s 步长，仅约束附加量。
            extra_ = std::min(extra_ + .01, .20 * std::min(speed, .90));
            if (speed > 0.)
                in.velocityWeight += extra_ / speed;
        }

        if (quiet_ < settleTicks) {
            quiet_ = speed <= .05 ? quiet_ + 1 : 0;
            if (quiet_ < settleTicks)
                in.phase = Phase::Brake;
            return;
        }
        relative_ += in.x[1] * .001;
        in.x[0] = relative_;
    }

private:
    // 与离线驻车统计相同，连续 50 ms 处于 0.05 m/s 内才认为静止。
    static constexpr unsigned settleTicks = 50;
    unsigned quiet_ = 0;
    bool driven_ = false;
    double relative_ = 0., extra_ = 0.;
};

// 本拍实际送入联合反馈的输入与计算结果，供发送后日志只读采样。
struct NormalFrame {
    Input input{};
    Prediction command{};
    int64_t compute_ns = 0;
};
} // namespace direct::control::lqr14
