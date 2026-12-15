#pragma once
#include "io/receive_epoch.hpp"
#include <algorithm>

namespace direct::control {

// 每路独有。只有控制层确认接收的有效样本才推进静默期限。
class SerialRecovery {
public:
    static constexpr int64_t retry_ns = recovery_timing::ns(recovery_timing::serial_retry);

    SerialRecovery(int64_t timeout_ns, bool wait_first)
        : timeout_ns_(timeout_ns), wait_first_(wait_first) {}

    void opened(int64_t now) noexcept {
        epoch_.reopened(true, now);
        floor_ = now;
    }
    void open_failed(int64_t now) noexcept { epoch_.disconnected(now, retry_ns); }
    void disconnected(int64_t now) noexcept { epoch_.disconnected(now, retry_ns); }
    bool retry_due(int64_t now) const noexcept { return epoch_.retry_due(now); }
    ReceiveLinkState state() const noexcept { return epoch_.state(); }
    uint64_t generation() const noexcept { return epoch_.generation(); }

    // 过期只换代、清空解析器。持续无新样本才关闭端口并安排重开。
    bool update(int64_t now, int64_t accepted_ns) noexcept {
        if (state() == ReceiveLinkState::Disconnected)
            return false;
        if (accepted_ns >= floor_ && accepted_ns <= now && accepted_ns > last_accepted_) {
            last_accepted_ = accepted_ns;
            epoch_.valid(accepted_ns);
        }
        // 首次静默须先超过原反馈期限，再等一个重试周期。重开后仍无新帧则每 100 ms 再试。
        const bool awaiting_reopen_data = generation() != 0 && last_accepted_ < floor_;
        const auto silence_ns = awaiting_reopen_data ? retry_ns : timeout_ns_ + retry_ns;
        if ((!wait_first_ || last_accepted_ >= 0) &&
            now - std::max(floor_, last_accepted_) >= silence_ns) {
            epoch_.disconnected(now, 0);
            return true;
        }
        return epoch_.expire(now, timeout_ns_);
    }

private:
    ReceiveEpoch epoch_;
    const int64_t timeout_ns_;
    const bool wait_first_;
    int64_t floor_ = -1, last_accepted_ = -1;
};

// 硬断开后必须收到连续新样本；开口成功、旧样本和单个首帧均不能放行。
class SerialReadmission {
public:
    void disconnect(int64_t now) noexcept {
        disconnected_ns = now;
        since_ = ready_ns = -1;
    }
    void invalidate() noexcept {
        if (ready_ns < 0)
            since_ = -1;
    }
    void accepted(int64_t stamp, int64_t previous, int64_t timeout) noexcept {
        if (disconnected_ns < 0 || stamp <= disconnected_ns || ready_ns >= 0)
            return;
        if (since_ < 0 || previous < 0 || stamp < previous || stamp - previous > timeout)
            since_ = stamp;
        if (stamp - since_ >= timeout)
            ready_ns = stamp;
    }
    bool pending(int64_t latest) const noexcept {
        return latest >= 0 && (latest != disconnected_ns || ready_ns < 0);
    }
    int64_t disconnected_ns = -1, ready_ns = -1;
private:
    int64_t since_ = -1;
};
}
