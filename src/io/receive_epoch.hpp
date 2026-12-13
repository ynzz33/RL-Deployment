#pragma once
#include <cstdint>

namespace direct::control {
// 只跟踪两路都停更的同一次故障。任一路有新反馈就废弃旧重试记录。
class DualSerialRecovery {
public:
    enum class Action { Wait, ReopenRemote, Restart };

    Action update(int64_t now, bool both_stale, uint64_t imu_attempts, uint64_t rc_attempts,
                  bool both_open_failed = false) {
        if (!both_stale) {
            since_ = -1;
            return Action::Wait;
        }
        if (since_ < 0) {
            since_ = now;
            imu_baseline_ = imu_attempts;
            rc_baseline_ = rc_attempts;
            requested_ = false;
        }
        const auto elapsed = now - since_;
        if (elapsed >= 3000000000LL && !requested_ && rc_attempts == rc_baseline_) {
            requested_ = true;
            return Action::ReopenRemote;
        }
        // 两路实际打开均报 I/O 错误时，沿用 3 s 静默期。节点短暂消失仍允许 8 s 原地恢复。
        const int64_t restart_after = both_open_failed ? 3000000000LL : 8000000000LL;
        if (elapsed >= restart_after && imu_attempts > imu_baseline_ && rc_attempts > rc_baseline_)
            return Action::Restart;
        return Action::Wait;
    }

private:
    int64_t since_ = -1;
    uint64_t imu_baseline_ = 0, rc_baseline_ = 0;
    bool requested_ = false;
};

// Ready 表示已观察到有效/候选协议包，不代表获得出力许可。
enum class ReceiveLinkState : uint8_t {
    WaitingValid,
    Ready,
    Disconnected
};
enum class DeviceFaultSource : uint8_t {
    None,
    Queue,
    CanFormat,
    CanDriver,
    ImuSerial,
    RemoteSerial,
    UsbIdentity,
    Send,
    ReceiverException,
    CanTxCompletion
};

struct LiveDeviceDiagnostics {
    bool valid = false, fault_latched = false;
    DeviceFaultSource first_fault = DeviceFaultSource::None;
    ReceiveLinkState imu_state = ReceiveLinkState::WaitingValid,
                     remote_state = ReceiveLinkState::WaitingValid;
    uint64_t imu_generation = 0, remote_generation = 0, imu_reopen_attempts = 0, remote_reopen_attempts = 0;
    uint64_t imu_serial_errors = 0, remote_serial_errors = 0;
    uint64_t can_errors = 0, can_drops = 0, can_invalid = 0;
    uint64_t can_clock_steps = 0, can_clock_discards = 0;
    uint64_t can_invalid_format = 0, can_timestamp_missing = 0, can_timestamp_invalid = 0;
    int can_last_invalid_role = -1;
    uint64_t transport_fault_epoch = 0;
    DeviceFaultSource last_fault = DeviceFaultSource::None;
};

// 仅管理接收会话，不清除执行器或控制故障锁存。
class ReceiveEpoch {
public:
    static constexpr int64_t reopen_interval_ns = 1000000000; // 与独立观察工具一致，每秒重试一次。

    ReceiveLinkState state() const noexcept {
        return state_;
    }

    uint64_t generation() const noexcept {
        return generation_;
    }

    // 记录有效包时刻 now（单调纳秒），将接收状态置为 Ready。
    void valid(int64_t now) noexcept {
        last_valid_ = now;
        state_ = ReceiveLinkState::Ready;
    }

    // now/timeout 均为纳秒；协议过期时推进代次，等待新有效包。
    bool expire(int64_t now, int64_t timeout) noexcept {
        if (state_ != ReceiveLinkState::Ready || now < last_valid_ || now - last_valid_ <= timeout)
            return false;
        ++generation_;
        last_valid_ = -1;
        state_ = ReceiveLinkState::WaitingValid;
        return true;
    }

    // 标记断开并安排下一次重连。时间及等待间隔单位均为纳秒。
    void disconnected(int64_t now, int64_t delay_ns = reopen_interval_ns) noexcept {
        if (state_ != ReceiveLinkState::Disconnected)
            ++generation_;
        state_ = ReceiveLinkState::Disconnected;
        last_valid_ = -1;
        retry_at_ = now + delay_ns;
    }

    // 判断当前单调时刻是否到达重连时间。
    bool retry_due(int64_t now) const noexcept {
        return state_ == ReceiveLinkState::Disconnected && now >= retry_at_;
    }

    // 根据重开结果等待新包，或从 now 起延后重试。
    void reopened(bool success, int64_t now) noexcept {
        if (success)
            state_ = ReceiveLinkState::WaitingValid;
        else
            retry_at_ = now + reopen_interval_ns;
    }

private:
    ReceiveLinkState state_ = ReceiveLinkState::WaitingValid;
    uint64_t generation_ = 0;
    int64_t last_valid_ = -1, retry_at_ = 0;
};
}
