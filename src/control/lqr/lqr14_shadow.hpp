#pragma once

#include <array>
#include <cstdint>
#include <iosfwd>
#include <vector>

// 14 态数值计算，供独立回放、只读旁路和 NORMAL 实时反馈共用，不含发送接口。
namespace direct::control::lqr14 {

using Pair = std::array<double, 2>;
using Hips = std::array<double, 4>;

struct Input {
    // 首项为原里程计相对位移。余下按速度、偏航、左摆、右摆、俯仰、横滚、髋高排列。
    // 角度 rad、高度 m。速度和角速度沿用本拍已融合、已滤波的值。
    std::array<double, 14> x{};
    Pair length{}, reference{}, rate{}; // 实测腿长、斜坡长度、斜坡速度
    double speed = 0, yawRate = 0, lengthCommand = 0;
    // 实际力映射和本拍补偿，顺序为左前、左后、右前、右后。
    Hips forceMap{}, torqueMap{}, spring{}, gravity{};
    // J1 只读取目标、物理前馈、转向预算。不包含 10+4 的增益或反馈输出。
    std::array<double, 14> target{};
    Pair support{};
    double yawLimit = 0;
    bool guardActive = false;
};

enum class Phase : uint8_t {
    Invalid,
    Drive,
    Brake,
    Hold
};

struct Prediction {
    Phase phase = Phase::Invalid;
    bool outsideGrid = false, floor = false, wheelLimited = false, hipLimited = false;
    std::array<double, 6> raw{}; // TwL, TwR, TBL, TBR, FL, FR，限幅前，Tp = -TB
    Pair wheels{}, axial{}, swing{};
    Hips hips{}; // 映射、补偿、限幅后的预测值，N·m
    double positionError = 0, velocityError = 0, relative = 0, integral = 0;
    double speedCap = 0, fraction = 1, blend = 0;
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
