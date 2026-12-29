#pragma once

#include <array>
#include <cstdint>
#include <iosfwd>
#include <vector>

// 14 态数值计算，供独立回放、只读旁路和 NORMAL 实时反馈共用，不含发送接口。
namespace direct::control::lqr14 {

using Pair = std::array<double, 2>;
using Hips = std::array<double, 4>;

enum class Phase : uint8_t {
    Invalid,
    Drive,
    Brake,
    Hold
};

struct Input {
    // 首项为原里程计相对位移。余下按速度、偏航、左摆、右摆、俯仰、横滚、髋高排列。
    // 角度 rad、高度 m。速度和角速度沿用本拍已融合、已滤波的值。
    std::array<double, 14> x{};
    Pair length{}, reference{}, rate{}; // 实测腿长、斜坡长度、斜坡速度
    double speed = 0, yawRate = 0, lengthCommand = 0;
    // 实际力映射和本拍补偿，顺序为左前、左后、右前、右后。
    Hips forceMap{}, torqueMap{}, spring{}, gravity{};
    // 联合表使用同一拍的十四态参考、物理前馈和转向预算。
    std::array<double, 14> target{};
    Pair support{};
    double yawLimit = 0;
    bool guardActive = false;
    // speed 保留原始指令。speedPlan 是窗口目标，target[1] 是步进后真正进入 K 的参考。
    double speedPlan = 0.;
    // 仅低腿双支撑驻车启用。相对轮速为两轮平均线速度减融合速度，m/s。
    double parkShare = 0., relativeWheelSpeed = 0.;
    double velocityWeight = 1.;
    // NORMAL 速度误差列的硬上限（m/s）。历史联合表回放和腾空输入默认不启用。
    double velocityErrorLimit = 0.;
    // 只修正联合反馈的速度误差，单位 m/s。实际速度、速度参考和锁点均不改写。
    double stopDamping = 0., stopBias = 0.;
    Phase phase = Phase::Hold;
    // 驾驶基准 rad 与本拍过渡目标 target[2] 分开。锁后回正需求 rad/s 纳入原偏航预算。
    double yawAnchor = 0., yawRateWeight = 1., yawReturnRate = 0.;
    bool yawCaptured = false;
};

struct Prediction {
    Phase phase = Phase::Invalid;
    // floor 保留旧 CSV 的列序，新计算没有固定轴力下界。
    bool outsideGrid = false, floor = false, wheelLimited = false, hipLimited = false;
    std::array<double, 6> raw{}; // TwL, TwR, TBL, TBR, FL, FR，限幅前，Tp = -TB
    Pair wheels{}, axial{}, swing{};
    Hips hips{}; // 映射、补偿、限幅后的预测值，N·m
    double positionError = 0, velocityError = 0, relative = 0, integral = 0;
    double yawError = 0, yawRateError = 0, yawScale = 1;
    double speedCap = 0, fraction = 1, blend = 0;
    double parkWheel = 0.; // 分配前每轮同向驻车修正，N·m
};

class Bank {
public:
    // 仅在非实时线程读表。R3 和 J1 各自对应 MATLAB 的同名导出格式。
    explicit Bank(std::istream& file);

    uint32_t id() const noexcept {
        return id_;
    }
    bool joint() const noexcept {
        return joint_;
    }
    // 仅在构造阶段加载。默认实例和显式指定文件的实例使用相同的联合表校验。
    static const Bank& installed();
    const Bank& requireJoint() const;
    // 仅用于飞行摆腿及 J1 历史对照。和 NORMAL 的 C22 独立锁定版本。
    static const Bank& installedAir();
    const Bank& requireJ1() const;
    // 使用与原始请求裁剪相同的表内限矩，单位 N·m。
    double wheelLimit() const noexcept;
    double hipLimit() const noexcept;
    // 腾空仅取联合表对应的腿摆子矩阵，返回限幅后的两侧 Tp，单位 N·m。
    bool airSwing(const Input& in, double limit, float tp[2]) const noexcept;

private:
    friend class Shadow;
    using Gain = std::array<double, 84>;
    void lookup(const Input&, double brakeWeight, Gain&) const noexcept;
    double staticForce(double height) const noexcept;
    std::vector<double> data_;
    uint32_t id_ = 0;
    bool joint_ = false;
};

// 每个连续 NORMAL 片段单独持有一份记忆。表的生命周期需覆盖此实例。
class Shadow {
public:
    explicit Shadow(const Bank& bank) : bank_(bank) {
    }

    void reset() noexcept;
    Prediction step(const Input&) noexcept;

private:
    Prediction finish(const Input&, Prediction) noexcept;
    const Bank& bank_;

    struct History {
        bool started = false, locked = false;
        double yaw = 0, yawLimit = 0, drive = 0, relative = 0, integral = 0, ready = 0, age = 0;
    } history_;
};
} // namespace direct::control::lqr14
