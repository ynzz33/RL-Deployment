// 限时轮电流点动，逐次检查反馈与绝对期限。
#include "wheel_pulse.hpp"
#include "feedback_deadlines.hpp"
#include <cmath>
#include <stdexcept>

namespace direct::control {
WheelPulseResult run_wheel_pulse(WheelPulseIo& io,
                                 const std::array<float, 2>& torque,
                                 int64_t duration,
                                 const std::atomic<bool>& stop,
                                 bool check_only) {
    // 先检查反馈与目标，再限时提交轮电流；停止、超时或失败均进入归零。
    if (duration <= 0 || duration > 30000000000LL)
        throw std::invalid_argument("Invalid pulse duration");
    for (float value : torque)
        if (!std::isfinite(value) || std::abs(value) > ChassisCalibration::wheel_torque_max)
            throw std::invalid_argument("Wheel torque outside calibrated range");
    if (torque[0] == 0 && torque[1] == 0 && !check_only)
        throw std::invalid_argument("Pulse must specify a nonzero torque");
    TorqueCommand command{};
    command.valid = true;
    command.wheels = torque;
    const auto bytes = MotorOutput::encode(command)[4].data;
    WheelPulseResult result;
    const auto health = [&](const WheelPulseSample& sample, int64_t now) {
        if (stop.load(std::memory_order_acquire))
            return Status::Stopped;
        if (sample.fault || !sample.log_ok || sample.foreign_control)
            return Status::TransportFault;
        for (auto received : sample.received_ns)
            if (!source_fresh(now, received, ChassisConfig{}.dji_timeout_ns))
                return Status::DjiTimeout;
        return Status::Running;
    };
    io.phase(0);
    const auto startup_end = io.now() + 1000000000;
    WheelPulseSample sample;
    while (io.now() < startup_end) {
        sample = io.poll();
        if (stop.load() || sample.fault || !sample.log_ok || sample.foreign_control) {
            result.reason = health(sample, io.now());
            return result;
        }
        io.wait_until(io.now() + 1000000);
    }
    sample = io.poll();
    result.reason = health(sample, io.now());
    if (result.reason != Status::Running)
        return result;
    result.ready = true;
    result.reason = Status::Idle;
    if (check_only)
        return result;

    struct Withdraw {
        WheelPulseIo& io;
        WheelPulseResult& result;
        bool active = false;

        void run() noexcept {
            if (!active)
                return;
            io.phase(2);
            const std::array<uint8_t, 8> zero{};
            for (unsigned i = 0; i < 3; ++i) {
                ++result.zero_attempts;
                if (io.submit(zero, 0) == Status::Running)
                    ++result.zero_accepted;
                io.wait_until(io.now() + 10000000);
            }
            active = false;
        }

        ~Withdraw() {
            run();
        }
    } withdrawal{io, result};

    io.phase(1);
    const auto end = io.now() + duration;
    auto next = io.now();
    while (io.now() < end) {
        sample = io.poll();
        const auto now = io.now();
        const auto status = health(sample, now);
        if (status != Status::Running) {
            result.reason = status;
            break;
        }
        if (now >= end)
            break;
        withdrawal.active = true; // 首次提交被拒绝时也执行撤出。
        const auto sent = io.submit(bytes, end);
        if (sent != Status::Running) {
            result.reason = sent;
            break;
        }
        ++result.accepted;
        next += 1000000;
        if (next < io.now())
            next = io.now() + 1000000; // 不集中补发错过节拍的命令。
        io.wait_until(next);
    }
    withdrawal.run();
    return result;
}
}
