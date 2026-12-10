#pragma once
#include "motor_output.hpp"
#include <array>

namespace direct::control {
struct WheelPulseSample {
    std::array<int64_t, 2> received_ns{-1, -1};
    bool fault = false, log_ok = true, foreign_control = false;
};

class WheelPulseIo {
public:
    virtual ~WheelPulseIo() = default;
    virtual int64_t now() const noexcept = 0;
    virtual WheelPulseSample poll() = 0;
    // 撤出允许提交零值；每次非零提交前仍须检查停止、反馈年龄和绝对期限。
    virtual Status submit(const std::array<uint8_t, 8>&, int64_t deadline_ns) noexcept = 0;
    virtual void wait_until(int64_t) noexcept = 0;
    virtual void phase(unsigned) noexcept = 0;
};

struct WheelPulseResult {
    bool ready = false;
    Status reason = Status::Idle;
    unsigned accepted = 0, zero_attempts = 0, zero_accepted = 0;
};

// torque 为左右轮力矩（N·m），duration_ns 为持续纳秒；stop 可中止，check_only 仅做启动检查。
WheelPulseResult run_wheel_pulse(WheelPulseIo&,
                                 const std::array<float, 2>& torque,
                                 int64_t duration_ns,
                                 const std::atomic<bool>& stop,
                                 bool check_only = false);
}
