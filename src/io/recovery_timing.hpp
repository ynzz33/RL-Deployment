#pragma once
#include <algorithm>
#include <chrono>
#include <cstdint>

namespace direct::control::recovery_timing {
using namespace std::chrono_literals;

// 串口重开和进程启动的时间预算。反馈撤出、实机验收、CAN 撤出重试独立计时。
inline constexpr auto serial_retry = 100ms;
inline constexpr auto retry_first = 50ms;
inline constexpr auto retry_max = 300ms;
inline constexpr auto usb_probe = 200ms;
inline constexpr auto paired_io_error = 2s;
inline constexpr auto paired_stale = 4s;
inline constexpr auto role_discovery = 4s;
inline constexpr auto readiness = 4s;
inline constexpr auto healthy = 1s;
inline constexpr auto withdrawal_retry = 100ms;
inline constexpr auto can_stall_rebind = 500ms;

constexpr int64_t ns(std::chrono::nanoseconds value) noexcept { return value.count(); }

// 与旧车 can_bus.h 一致，首次 10 ms，随后翻倍。整路 Bus-Off 最多重启六次。
inline constexpr unsigned can_restart_limit = 6;
constexpr auto can_delay(unsigned attempt) noexcept {
    return std::chrono::milliseconds(std::min(500u, 10u << std::min(attempt, 6u)));
}

// 从一次失败操作完成后计时。串口收到有效新样本后才复位退避。
class RetryBackoff {
public:
    std::chrono::milliseconds delay() const noexcept { return delay_; }
    void advance() noexcept { delay_ = std::min(retry_max, delay_ * 2); }
    void reset() noexcept { delay_ = retry_first; }
private:
    std::chrono::milliseconds delay_ = retry_first;
};
}
