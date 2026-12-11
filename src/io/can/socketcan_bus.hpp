#pragma once
#include "dm_can_receiver.hpp"
#include "socketcan.hpp"
#include "socketcan_link.hpp"
#include <array>
#include <atomic>
#include <vector>

namespace direct::control {
// 仅存放已提交帧的确认信息，不重发。满时不再给内核追加待发帧。
class CanTxWindow {
public:
    bool full() const noexcept { return size_ == pending_.size(); }
    unsigned available() const noexcept { return unsigned(pending_.size()) - size_; }
    unsigned size() const noexcept { return size_; }
    bool expired(int64_t now, int64_t timeout) const noexcept {
        return size_ && now >= pending_[0].submitted && now - pending_[0].submitted > timeout;
    }
    void submitted(uint32_t id, const std::array<uint8_t, 8>& data, int64_t now) noexcept;
    bool confirm(const CanFrame& frame) noexcept;

private:
    struct Entry {
        uint32_t id;
        std::array<uint8_t, 8> data;
        int64_t submitted;
    };
    std::array<Entry, 10> pending_{}; // 与该版 gs_usb 每通道 GS_MAX_TX_URBS 对齐。
    unsigned size_ = 0;
};

// 将内核入队时间映射到控制时钟。时钟跳变时作废旧时间域内的积压帧。
class CanReceiveClock {
public:
    void reset(int64_t steady, int64_t wall) noexcept {
        floor_ = steady;
        offset_ = wall - steady;
    }
    int64_t convert(const CanFrame& frame, int64_t steady, int64_t wall) noexcept;
private:
    int64_t floor_ = 0, offset_ = 0;
};

// 只适配传输。输出沿用原有逻辑通道 0（髋）与 1（轮），不解码电机协议。
class SocketCanBus {
public:
    void open(const std::string& serial, const std::string& address, int hip_id, bool configure);
    void close();
    bool same_session(const std::string& serial) const;
    // 仅接收线程调用，控制线程只访问发送套接字及原子健康标志。
    void check_links() noexcept;
    bool interface_removed() noexcept;
    const std::vector<DmCanFrame>& take_frames();
    DmCanStats stats() const noexcept { return counters_; }
    bool healthy() const noexcept { return healthy_.load(); }
    // 仅控制线程读取 TX 回显。成功是驱动完成，不能代替设备使能反馈。
    bool poll_tx(int64_t now, int64_t hip_timeout, int64_t wheel_timeout) noexcept;
    unsigned pending(unsigned role) const noexcept { return windows_[role].size(); }
    bool has_pending() const noexcept { return pending(0) || pending(1); }
    bool tx_room(unsigned role, unsigned reserve = 0) noexcept;
    bool send_frame(int index, uint32_t id, const std::array<uint8_t, 8>& data,
                    bool fd, bool brs, uint8_t channel) noexcept;

private:
    CanPair pair_;
    CanLinkEvents events_;
    unsigned hip_ = 0;
    std::array<SocketCan, 2> rx_, tx_;
    std::array<CanTxWindow, 2> windows_;
    bool drain_confirmations(unsigned role) noexcept;
    std::array<uint32_t, 2> drops_{};
    std::atomic<bool> healthy_{false};
    std::vector<DmCanFrame> frames_;
    DmCanStats counters_{};
    CanReceiveClock clock_;
    bool receive_one(unsigned role);
};
}
