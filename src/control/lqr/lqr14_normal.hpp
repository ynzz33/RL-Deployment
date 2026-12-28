#pragma once
#include "lqr14_d2.hpp"
#include <algorithm>
#include <cmath>

namespace direct::control::lqr14 {
// 速度参考只属于连续 NORMAL。先限制目标，再按 1 ms 步进，急变时不裁剪实测速。
class SpeedReference {
public:
    void prepare(Input& in) noexcept {
        const double v = in.x[1];
        if (in.speed != 0.) {
            const double requested = std::clamp(in.speed, -maxTarget, maxTarget);
            in.speedPlan = std::clamp(std::clamp(requested, v - errorWindow, v + errorWindow),
                                      -maxTarget, maxTarget);
        } else {
            in.speedPlan = 0.;
            // 双回中后只收小原方向目标。大摆角制动给腿留余量，不向反方向给速。
            if (in.yawRate == 0. && v * reference_ > 0.) {
                const double gap = brakeWindow(in);
                const double reduced = std::max(0., std::abs(v) - gap);
                in.speedPlan = std::copysign(std::min(std::abs(reference_), reduced), reference_);
            }
        }
        const double delta = in.speedPlan - reference_;
        if (std::abs(delta) <= step)
            reference_ = in.speedPlan;
        else
            reference_ += std::copysign(step, delta);
        in.target[1] = reference_;
    }

private:
    static constexpr double maxTarget = 3., errorWindow = 4., step = .10;

    static double brakeWindow(const Input& in) noexcept {
        double peak = 0.;
        for (unsigned i : {4u, 6u})
            peak = std::max({peak, std::abs(in.x[i]), std::abs(in.x[i] + .030 * in.x[i + 1])});
        const double degrees = peak * (180. / 3.14159265358979323846);
        return std::clamp(.78 + .04 * (15. - degrees), .65, .90);
    }

    double reference_ = 0.;
};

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
        // 斜坡尚未回零时不锁点，也不放大尚未释放的驾驶参考。
        if (in.target[1] != 0.) {
            quiet_ = 0;
            in.phase = Phase::Brake;
            return;
        }
        if (driven_) {
            // 仅在零参考下给速度误差列增加少量阻尼，增量随实际速度过零。
            // 取参考车的 0.9 m/s 窗口和每毫秒 0.01 m/s 步长，仅约束附加量。
            extra_ = std::min(extra_ + .01, .15 * std::min(speed, .90));
            if (speed > 0.)
                in.velocityWeight += extra_ / speed;
        }

        // 位置锁点保持到给杆，受扰滑行时仍计算相对误差。
        quiet_ = speed <= .05 ? std::min(quiet_ + 1, settleTicks) : 0;
        if (!locked_) {
            locked_ = settled();
            if (!locked_)
                in.phase = Phase::Brake;
            return;
        }
        relative_ += in.x[1] * .001;
        in.x[0] = relative_;
    }

    bool settled() const noexcept {
        return quiet_ == settleTicks;
    }

    bool hasDriven() const noexcept {
        return driven_;
    }

private:
    // 与离线驻车统计相同，连续 50 ms 处于 0.05 m/s 内才认为静止。
    static constexpr unsigned settleTicks = 50;
    unsigned quiet_ = 0;
    bool driven_ = false, locked_ = false;
    double relative_ = 0., extra_ = 0.;
};

// 每个 NORMAL 片段一份。先用原始杆量推进纵向，再调整停车航向，角度 rad、转速 rad/s。
class Parking {
public:
    void reset() noexcept {
        *this = {};
    }

    void prepare(Input& in) noexcept {
        speed_.prepare(in);
        longitudinal_.prepare(in);
        in.yawAnchor = in.target[2];
        in.yawCaptured = false;
        in.yawRateWeight = 1.;
        in.yawReturnRate = 0.;

        // 初始起身沿用原投入航向，尚未驾驶时不重新锁向。
        if (!longitudinal_.hasDriven())
            return;

        if (in.phase == Phase::Drive) {
            if (in.yawRate != 0.) {
                // 主动转向当拍完全交还原驾驶参考。
                turning_ = true;
                remaining_ = 0;
            } else if (turning_) {
                // 行进中只松转向杆时，先跟随余转，再独立交还新航向。
                in.target[2] = yaw_ = in.x[2];
                countYaw(in.x[3]);
                if (quiet_ == quietTicks) {
                    in.yawCaptured = true;
                    in.yawAnchor = yaw_;
                    turning_ = false;
                    quiet_ = 0;
                }
                return;
            } else if (centered_ && (!holding_ || remaining_)) {
                // 短暂回中后只给纵速，从临时目标平滑退回原驾驶方向。
                transition(in.yawAnchor, blendTicks);
            }
            centered_ = quiet_ = 0;
            holding_ = false;
            if (!remaining_)
                yaw_ = in.yawAnchor;
        } else {
            turning_ = false;
            if (!centered_)
                transition(in.x[2], releaseTicks);
            centered_ = std::min(centered_ + 1, blendTicks);
            in.yawRateWeight += extraDamping * centered_ / blendTicks;
            if (!holding_) {
                countYaw(in.x[3]);
                // 保留短回中撤销窗口，纵向未停稳不再阻塞航向捕获。
                if (centered_ == blendTicks && quiet_ == quietTicks) {
                    // 只采样一次。即使随后受扰，过渡终点也不再跟随实测航向。
                    holding_ = true;
                    transition(in.x[2], blendTicks);
                }
            }
        }
        if (remaining_) {
            --remaining_;
            yaw_ = destination_ + remaining_ * step_;
        }
        in.target[2] = yaw_;
        // 过渡中重新给杆仍可撤销候选。完成后才写回驾驶基准，并纠正锁定后的角差。
        if (holding_ && !remaining_) {
            in.yawCaptured = true;
            in.yawAnchor = destination_;
            in.yawReturnRate = wrap(in.yawAnchor - in.x[2]) / returnSeconds;
        }
    }

private:
    // 1 kHz。回中首拍即开始制动，300 ms 是临时目标的过渡时间，不是停车等待时间。
    static constexpr unsigned releaseTicks = 300, blendTicks = 50, quietTicks = 30;
    static constexpr double extraDamping = .30, quietRate = .10, returnSeconds = 1.;

    static double wrap(double delta) noexcept {
        return std::atan2(std::sin(delta), std::cos(delta));
    }

    void countYaw(double rate) noexcept {
        quiet_ = std::abs(rate) <= quietRate ? std::min(quiet_ + 1, quietTicks) : 0;
    }

    void transition(double destination, unsigned ticks) noexcept {
        // 终点取与上一拍最近的等价角，跨 ±π 时目标本身也连续。
        const double delta = destination - yaw_;
        destination_ = std::abs(delta) > std::acos(-1.) ? yaw_ + wrap(delta) : destination;
        step_ = (yaw_ - destination_) / ticks;
        remaining_ = ticks;
    }

    SpeedReference speed_{};
    Longitudinal longitudinal_{};
    bool holding_ = false, turning_ = false;
    unsigned centered_ = 0, quiet_ = 0, remaining_ = 0;
    double yaw_ = 0., destination_ = 0., step_ = 0.;
};

// 本拍实际送入联合反馈的输入与计算结果，供发送后日志只读采样。
struct NormalFrame {
    Input input{};
    Prediction command{};
    D2Result allocation{};
    int64_t compute_ns = 0;
};
} // namespace direct::control::lqr14
