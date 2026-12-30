#pragma once
#include "lqr14_d2.hpp"
#include <algorithm>
#include <cmath>

namespace direct::control::lqr14 {
// 速度参考只属于连续 NORMAL。先限制目标，再按 1 ms 步进，急变时不裁剪实测速。
class SpeedReference {
public:
    static constexpr double errorWindow = 4.;

    void prepare(Input& in, double blend, bool locked) noexcept {
        const double v = in.x[1];
        if (in.speed != 0. || in.yawRate != 0.)
            centered_ = 0;
        else
            centered_ = std::min(centered_ + 1, 2 * releaseTicks);
        if (in.speed != 0.) {
            in.speedPlan = in.speed;
            // 同时转向和追速时，按转杆比例收小超过 1.5 m/s 的加速需求。
            // 满转最多收掉半个纵杆，不翻转指令。减速、直行和历史 J1 不受影响。
            if (in.yawRate != 0. && blend > 0.) {
                constexpr double fullTurn = 5.; // rad/s，对应本车双杆映射
                const double turn = std::min(1., std::abs(in.yawRate) / fullTurn);
                const double direction = std::copysign(1., in.speed);
                const double gap = direction * (in.speed - v);
                const double excess = std::clamp(gap - 1.50, 0., std::abs(in.speed));
                // 双腿向指令反向摆时，速度项可抵消部分腿摆轮矩。均角超过 0.15 rad
                // 后逐步保留这部分作用，最少仍执行原收小量的 20%。
                const double swing = -.5 * direction * (in.x[4] + in.x[6]);
                const double share = std::clamp((.28 - swing) / .13, .20, 1.);
                in.speedPlan -= direction * .50 * blend * share * turn * excess;
            }
            // 反打时两腿先摆出、俯仰后增大。用 30 ms 前瞻的双腿均角提前收小反向需求。
            // 实测均长 0.20–0.26 m、预计摆角 0.30–0.40 rad 线性接入。
            if (in.speed * v < 0. && blend > 0.) {
                const double direction = std::copysign(1., in.speed);
                const double meanLength = .5 * (in.length[0] + in.length[1]);
                const double swing = -.5 * direction * (in.x[4] + in.x[6] + .030 * (in.x[5] + in.x[7]));
                const double lengthShare = std::clamp((meanLength - .20) / .06, 0., 1.);
                const double swingShare = std::clamp((swing - .30) / .10, 0., 1.);
                // 降至 0.8 m/s 前逐渐退回原规划，保留速度项对大腿摆轮矩的抵消作用。
                const double reverseShare = std::clamp((std::abs(v) - .80) / .50, 0., 1.);
                // 只收掉追速差超过 3 m/s 的部分，最多回到零。下方仍按原窗口和步进处理。
                const double demand = std::abs(in.speedPlan);
                const double excess = std::clamp(demand + std::abs(v) - 3., 0., demand);
                in.speedPlan -= direction * blend * reverseShare * lengthShare * swingShare * excess;
            }
        } else {
            in.speedPlan = 0.;
            // H15 基础规划只收小原方向目标，保留大摆角余量。
            if (in.yawRate == 0. && v * reference_ > 0.) {
                const double progress = centered_ > releaseTicks ? double(centered_ - releaseTicks) / releaseTicks : 0.;
                const double gap = brakeWindow(in) * (1. + blend * progress * (brakeGap / .90 - 1.));
                const double reduced = std::max(0., std::abs(v) - gap);
                in.speedPlan = std::copysign(std::min(std::abs(reference_), reduced), reference_);
            }
        }
        proportionalBrake(in, blend, locked);
        // 驾驶、回中和反拉共用：先限目标，再限相对实测的误差，最后按原步进追踪。
        const double requested = std::clamp(in.speedPlan, -maxTarget, maxTarget);
        const double windowed = std::clamp(requested, v - errorWindow, v + errorWindow);
        // |v| > 7 时两区间无交集，参考仍守住 ±3，反馈误差单独限幅。
        in.speedPlan = std::clamp(windowed, -maxTarget, maxTarget);
        const double delta = in.speedPlan - reference_;
        if (std::abs(delta) <= step)
            reference_ = in.speedPlan;
        else
            reference_ += std::copysign(step, delta);
        in.target[1] = reference_;
    }

private:
    static constexpr double maxTarget = 3., step = .10;
    static constexpr unsigned releaseTicks = 300;
    static constexpr double brakeGap = 2.4; // 双回中最大速度差，保留原 30 ms 腿摆前瞻
    unsigned centered_ = 0;

    // 接管完成后，双杆回中首拍按融合车速锁定反拉方向。转向退出和反打后松杆同样适用。
    void proportionalBrake(Input& in, double blend, bool locked) noexcept {
        constexpr unsigned rise = 50; // 1 kHz，第 1 拍 2%，第 50 拍 100%
        const double v = in.x[1];
        if (centered_ == 0 || locked) {
            entryScale_ = 0.;
            return;
        }
        if (centered_ == 1 && blend == 1.) {
            direction_ = std::copysign(1., v);
            envelope_ = std::abs(v);
            const double yawSquared = in.x[3] * in.x[3];
            entryScale_ = std::clamp((envelope_ - .45) / .85, 0., 1.) / (1. + yawSquared * yawSquared);
        }
        if (entryScale_ == 0.)
            return;

        // 包络单调收小至零，避免反向追速或阻塞零参考补偿。重给杆仍走公共步进。
        const double speed = direction_ * v;
        envelope_ = std::min(speed, envelope_ - .0015);
        const double fade = std::clamp((envelope_ - .40) / .52, 0., 1.);
        // 持续回中 450–600 ms 再加深反拉。
        constexpr unsigned lateStart = 450, lateRise = 150;
        static_assert(lateStart + lateRise <= 2 * releaseTicks);
        const double late = std::clamp((double(centered_) - lateStart) / lateRise, 0., 1.);
        const double magnitude = (.50 + .30 * late) * std::max(0., speed) * fade * entryScale_;
        const double opposite = -direction_ * std::min({maxTarget, std::max(0., errorWindow - speed), magnitude});
        const double fraction = std::min(1., double(centered_) / rise);
        in.speedPlan += fraction * (opposite - in.speedPlan);
    }

    double direction_ = 0., envelope_ = 0., entryScale_ = 0.;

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

    bool locked() const noexcept {
        return locked_;
    }

private:
    // 与离线驻车统计相同，连续 50 ms 处于 0.05 m/s 内才认为静止。
    static constexpr unsigned settleTicks = 50;
    unsigned quiet_ = 0;
    bool driven_ = false, locked_ = false;
    double relative_ = 0., extra_ = 0.;
};

// 仅连续接地 NORMAL 使用。起身交接初期沿用 P1S10，随后逐步接入制动。
class StopAssist {
public:
    static constexpr unsigned holdRiseTicks = 200; // 1 kHz，位置和航向附加反馈共用

    static double holdShare(unsigned ticks) noexcept {
        return double(std::min(ticks, holdRiseTicks)) / holdRiseTicks;
    }

    // 只限制驻车参数的插值比例，实测腿长和几何解算不截断。
    static double lengthShare(const Pair& length) noexcept {
        constexpr double start = .18, full = .30;
        const double mean = .5 * (length[0] + length[1]);
        return std::clamp((mean - start) / (full - start), 0., 1.);
    }

    double advance() noexcept {
        age_ = std::min(age_ + 1, entryTicks + riseTicks);
        return age_ > entryTicks ? double(age_ - entryTicks) / riseTicks : 0.;
    }

    void prepare(Input& in, double blend, unsigned holdTicks) noexcept {
        in.stopDamping = in.stopBias = pending_ = 0.;
        // 不依赖上次是否给过纵杆。纯转向结束、零杆重新接管均能消除残余速度。
        if (in.speed != 0. || in.yawRate != 0. || in.target[1] != 0. || blend == 0.) {
            neutral_ = 0;
            bias_ = 0.;
            return;
        }

        neutral_ = std::min(neutral_ + 1, riseTicks);
        const double tilt = std::max({std::abs(in.x[4]), std::abs(in.x[6]),
                                      std::abs(in.x[8]), std::abs(in.x[10])});
        const double gain = std::min(blend, double(neutral_) / riseTicks) * attenuation(tilt / angleScale);
        const double slow = in.x[1] * attenuation(in.x[1] / speedScale);
        // 锁点当拍沿用原积分。只在输出未触限时提交本拍的积分和交接量。
        in.stopDamping = gain * damping * slow;
        in.stopBias = gain * bias_;
        pending_ = .001 * integralRate * gain * slow;
        if (!holdTicks)
            return;

        // 俯仰速率按 m/rad 折成反馈量。只进驻车慢分量，实测速度和积分都不加此项。
        const double feedback = slow + pitchRateGain * in.x[9];
        // 只释放制动带入的偏置，不衰减锁点后新积累的修正。重新锁定从当拍开始。
        if (holdTicks == 1) {
            transferStep_ = releaseFraction * bias_ / holdRiseTicks;
            slowFirst_ = slowSecond_ = feedback;
        }
        if (holdTicks <= holdRiseTicks)
            pending_ -= transferStep_;

        // 先保持原停车手感。第 500–1000 ms 再补位置和两级低通的慢速分量。
        slowFirst_ += holdAlpha * (feedback - slowFirst_);
        slowSecond_ += holdAlpha * (slowFirst_ - slowSecond_);
        const double late = holdTicks <= settleWait ? 0. : std::min(1., double(holdTicks - settleWait) / settleRise);
        const double legShare = lengthShare(in.length);
        const double correction = (holdPositionGain + late * legShare * extraPositionGain) * in.x[0] +
                                  (holdSpeedGain + late * legShare * extraSpeedGain) * slowSecond_ - slow +
                                  pitchCorrection(in.x[9], holdTicks, late, legShare);
        in.stopDamping += holdShare(holdTicks) * gain * std::clamp(correction, -holdLimit, holdLimit);
    }

    void commit(const Prediction& y) noexcept {
        if (y.phase != Phase::Invalid && !y.wheelLimited && !y.hipLimited)
            bias_ = std::clamp(bias_ + pending_, -biasLimit, biasLimit);
        pending_ = 0.;
    }

private:
    // 俯仰速率 rad/s。两级高通去掉慢摆，一级低通抑制快速噪声，返回有界的速度误差修正 m/s。
    double pitchCorrection(double rate, unsigned ticks, double share, double legShare) noexcept {
        if (ticks == 1) {
            pitchMean_ = rate;
            pitchResidual_ = pitchBand_ = 0.;
        }
        pitchMean_ += pitchHighAlpha * (rate - pitchMean_);
        const double residual = rate - pitchMean_;
        pitchResidual_ += pitchHighAlpha * (residual - pitchResidual_);
        pitchBand_ += pitchLowAlpha * (residual - pitchResidual_ - pitchBand_);
        // 锁点后先更新滤波历史，前 500 ms 不介入，在随后 500 ms 渐入。
        const double gain = pitchBandGain + legShare * extraPitchBandGain;
        return share * std::clamp(gain * pitchBand_, -pitchBandLimit, pitchBandLimit);
    }

    static double attenuation(double ratio) noexcept {
        const double square = ratio * ratio;
        return 1. / (1. + square * square);
    }

    static constexpr unsigned entryTicks = 500, riseTicks = 100; // 1 kHz
    static constexpr double angleScale = .20, speedScale = .45; // rad、m/s，连续衰减尺度
    static constexpr double damping = 2., integralRate = 2.5, biasLimit = .55;
    static constexpr double holdPositionGain = 5., holdSpeedGain = 4., holdLimit = .45; // 1/s、无量纲、m/s
    static constexpr double extraPositionGain = .5, extraSpeedGain = 1.;
    static constexpr double releaseFraction = .20, holdAlpha = .04, pitchRateGain = .20; // m/rad
    static constexpr unsigned settleWait = 500, settleRise = 500;
    static constexpr double pitchHighAlpha = .075, pitchLowAlpha = .20;
    static constexpr double pitchBandGain = 1.5, extraPitchBandGain = .5, pitchBandLimit = .045; // m/rad、m/s
    unsigned age_ = 0, neutral_ = 0;
    double bias_ = 0., pending_ = 0.;
    double transferStep_ = 0., slowFirst_ = 0., slowSecond_ = 0.;
    double pitchMean_ = 0., pitchResidual_ = 0., pitchBand_ = 0.;
};

// 每个 NORMAL 片段一份。先用原始杆量推进纵向，再调整停车航向，角度 rad、转速 rad/s。
class Parking {
public:
    void reset() noexcept {
        *this = {};
    }

    void prepare(Input& in, bool bothSupported = false) noexcept {
        in.velocityErrorLimit = SpeedReference::errorWindow;
        prepare(in, stop_.advance(), bothSupported);
    }

    // 历史 J1 MATLAB 桥固定旧参考，不将本轮 C22 制动混入对照。
    void prepareJ1(Input& in) noexcept {
        in.velocityErrorLimit = 0.;
        prepare(in, 0., false);
    }

    void commit(const Prediction& y) noexcept {
        stop_.commit(y);
    }

private:
    void prepare(Input& in, double blend, bool bothSupported) noexcept {
        speed_.prepare(in, blend, longitudinal_.locked());
        longitudinal_.prepare(in);
        // 自起后尚未给杆时，先完成接地交接与位置锁定。失去双支撑后重新确认。
        const bool driven = longitudinal_.hasDriven();
        const bool locked = in.phase == Phase::Hold && blend == 1.;
        const bool initial = !driven && locked && bothSupported;
        if (!initial)
            stable_ = 0;
        else if (stable_ < stableTicks)
            stable_ = settledEntry(in) ? stable_ + 1 : 0;
        const bool parked = locked && (driven || stable_ == stableTicks);
        holdTicks_ = parked ? std::min(holdTicks_ + 1, yawDampingTicks) : 0;
        stop_.prepare(in, blend, holdTicks_);
        if (holdTicks_ == 1)
            slowYawRate_ = in.x[3];
        else if (holdTicks_)
            slowYawRate_ += yawAlpha * (in.x[3] - slowYawRate_);
        in.yawAnchor = in.target[2];
        in.yawCaptured = false;
        in.yawRateWeight = 1.;
        in.yawReturnRate = 0.;

        // 不把起身时的余转采成新方向。只对原基准渐入有界反馈。
        if (!driven) {
            if (parked)
                holdYaw(in, true);
            return;
        }

        if (in.phase == Phase::Drive) {
            straightTicks_ = in.yawRate != 0. ? 0 : std::min(straightTicks_ + 1, straightTime);
            checkRebound_ = straightTicks_ == straightTime && in.speed * in.x[1] > 0.;
            reboundStep_ = 0.;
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
            if (!centered_) {
                releaseYaw_ = in.x[2];
                transition(in.x[2], releaseTicks);
            }
            centered_ = std::min(centered_ + 1, blendTicks);
            in.yawRateWeight += extraDamping * centered_ / blendTicks;
            if (!holding_) {
                countYaw(in.x[3]);
                // 制动中的航向反馈仍按原时序。仅直行且在运动中捕获的方向需要在锁点时复核。
                if (centered_ == blendTicks && quiet_ == quietTicks) {
                    checkRebound_ = checkRebound_ && in.phase == Phase::Brake && std::abs(in.x[1]) > .20;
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
            if (holdTicks_ == 1 && checkRebound_)
                checkHeading(in.x[2]);
            if (holdTicks_ && holdTicks_ <= reboundTicks && reboundStep_ != 0.) {
                destination_ += reboundStep_;
                in.target[2] = yaw_ = destination_;
            }
            holdYaw(in, false);
        }
    }

    // 双腿支撑、腿长斜坡接近结束、速度和姿态稳定连续 250 ms，才允许首次驻车增强。
    static bool settledEntry(const Input& in) noexcept {
        return std::abs(in.x[1]) <= .10 && std::abs(in.x[3]) <= .30 && std::abs(in.x[9]) <= .50 &&
               std::abs(in.x[4]) <= .15 && std::abs(in.x[6]) <= .15 &&
               std::abs(in.x[8]) <= .15 && std::abs(in.x[10]) <= .15 &&
               std::abs(in.rate[0]) <= .01 && std::abs(in.rate[1]) <= .01;
    }

    // 只在位置锁定时判断一次。若松杆方向比途中捕获的转向顶点更接近当前方向，
    // 保留两倍判别余量，沿最短弧修正四分之一，最多 0.08 rad。此后受扰不移动目标。
    void checkHeading(double yaw) noexcept {
        const double delta = wrap(releaseYaw_ - destination_);
        if (std::abs(delta) > .06 &&
            2. * std::abs(wrap(releaseYaw_ - yaw)) < std::abs(wrap(destination_ - yaw)))
            reboundStep_ = std::clamp(.25 * delta, -.08, .08) / reboundTicks;
    }

    void holdYaw(Input& in, bool initial) const noexcept {
        in.yawCaptured = true;
        in.yawAnchor = in.target[2];
        const double rate = wrap(in.yawAnchor - in.x[2]) / returnSeconds;
        const double share = StopAssist::holdShare(holdTicks_);
        const double lengthShare = holdTicks_ ? StopAssist::lengthShare(in.length) : 0.;
        const double gain = holdYawGain + lengthShare * extraYawGain;
        const double limit = holdYawLimit + lengthShare * extraYawLimit;
        in.yawReturnRate = initial ? share * std::clamp((1. + gain) * rate, -limit, limit)
                                   : rate + share * std::clamp(gain * rate, -limit, limit);
        // 只增强当前转速同向的慢分量。首次介入时基础阻尼也随 200 ms 渐入。
        const double lateShare = double(holdTicks_) / yawDampingTicks;
        const double aligned = lateShare * (lateYawDamping + lengthShare * extraLateDamping) +
                               share * lengthShare * extraYawDamping;
        in.yawRateWeight += share * (holdYawDamping + (initial ? extraDamping : 0.)) + aligned * yawShare(in.x[3]);
    }

    // 1 kHz。回中首拍即开始制动，300 ms 是临时目标的过渡时间，不是停车等待时间。
    static constexpr unsigned releaseTicks = 300, blendTicks = 50, quietTicks = 30;
    static constexpr double extraDamping = .30, quietRate = .10, returnSeconds = 1.;
    static constexpr unsigned yawDampingTicks = 1000;
    static constexpr unsigned stableTicks = 250, straightTime = 500, reboundTicks = 500;
    static constexpr double holdYawGain = 3., holdYawLimit = .18, holdYawDamping = .60, lateYawDamping = 2.40;
    static constexpr double extraYawGain = 4., extraYawLimit = .40, extraYawDamping = 2.80, extraLateDamping = 2.40;
    static constexpr double yawAlpha = .04;

    // 当前偏航速率 rad/s。仅取和实测同向、幅度不大于实测的部分，零速不产生力矩。
    double yawShare(double rate) const noexcept {
        if (rate * slowYawRate_ < 0.)
            return 0.;
        if (std::abs(rate) > std::abs(slowYawRate_))
            return std::abs(slowYawRate_ / rate);
        return 1.;
    }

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

    StopAssist stop_{};
    SpeedReference speed_{};
    Longitudinal longitudinal_{};
    unsigned stable_ = 0, straightTicks_ = 0;
    bool checkRebound_ = false;
    double releaseYaw_ = 0., reboundStep_ = 0.;
    bool holding_ = false, turning_ = false;
    unsigned centered_ = 0, quiet_ = 0, remaining_ = 0, holdTicks_ = 0;
    double yaw_ = 0., destination_ = 0., step_ = 0., slowYawRate_ = 0.;
};

// 每个连续 NORMAL 片段独立更新。在 C22 原横滚速率上补快慢低通之差，直流增益不变。
class TravelDamping {
public:
    // 先完成驾驶/制动/锁点判定。rawRate 为本拍与 x[11] 同轴同号的陀螺输入，rad/s。
    void apply(Input& in, double rawRate) noexcept {
        fast_ += .35 * (rawRate - fast_);
        slow_ += .08 * (rawRate - slow_);
        if (in.phase == Phase::Drive)
            driven_ = true;
        if (!driven_ || in.phase == Phase::Hold) {
            notchSeeded_ = false;
            ticks_ = 0;
            return;
        }
        // 锁点前已有连续 50 拍零参考低速确认，借此退到原滤波，不动驻车。
        if (in.phase == Phase::Drive || in.target[1] != 0. || std::abs(in.x[1]) > .05)
            ticks_ = std::min(ticks_ + 1, riseTicks);
        else if (ticks_)
            --ticks_;
        const double correction = std::clamp(.50 * (fast_ - slow_), -.35, .35);
        // 只对 NORMAL 行驶和制动的 C22 横滚速率做陷波，沿用原渐入和附加量上限。
        const double share = double(ticks_) / riseTicks;
        const double rate = in.x[11] + share * correction;
        in.x[11] += share * std::clamp(correction - .60 * rollBand9Hz(rate), -.35, .35);
    }

private:
    // 1 kHz 二阶带通，提取 9 Hz 分量（rad/s）。Q=4.5，带宽约 2 Hz。
    // w=2π·9/1000，a=sin(w)/(2Q)，系数依次为 a/(1+a)、2cos(w)/(1+a)、(1-a)/(1+a)。
    double rollBand9Hz(double rate) noexcept {
        if (!notchSeeded_) {
            rate1_ = rate2_ = rate;
            band1_ = band2_ = 0.;
            notchSeeded_ = true;
            return 0.;
        }
        constexpr double b = .00624064691822077, c = 1.9843417571042814, d = .9875187061635585;
        const double band = b * (rate - rate2_) + c * band1_ - d * band2_;
        rate2_ = rate1_;
        rate1_ = rate;
        band2_ = band1_;
        band1_ = band;
        return band;
    }

    bool notchSeeded_ = false;
    double rate1_ = 0., rate2_ = 0., band1_ = 0., band2_ = 0.;
    static constexpr unsigned riseTicks = 50; // 1 kHz
    bool driven_ = false;
    unsigned ticks_ = 0;
    double fast_ = 0., slow_ = 0.;
};

// 本拍实际送入联合反馈的输入与计算结果，供发送后日志只读采样。
struct NormalFrame {
    Input input{};
    Prediction command{};
    D2Result allocation{};
    int64_t compute_ns = 0;
};
} // namespace direct::control::lqr14
