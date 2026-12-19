#pragma once
#include "dm_can_receiver.hpp"
#include "socketcan.hpp"
#include "socketcan_link.hpp"
#include "reject_queue.hpp"
#include <array>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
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
    static constexpr int64_t invalid = -1, discarded = -2;
    void reset(int64_t steady, int64_t wall) noexcept {
        floor_ = steady;
        offset_ = wall - steady;
        draining_.fill(false);
    }
    void observed_empty(unsigned role) noexcept { draining_[role] = false; }
    uint64_t steps() const noexcept { return steps_; }
    int64_t convert(const CanFrame& frame, int64_t steady, int64_t wall, unsigned role) noexcept;
private:
    int64_t floor_ = 0, offset_ = 0;
    int64_t old_floor_ = 0, old_offset_ = 0;
    std::array<bool, 2> draining_{};
    uint64_t steps_ = 0;
};

// 只适配传输。输出沿用原有逻辑通道 0（髋）与 1（轮），不解码电机协议。
class SocketCanBus {
public:
    ~SocketCanBus();
    void open(const std::string& serial, const std::string& address, int hip_id, bool configure);
    void report_ready_rx() const noexcept;
    void close();
    bool same_session(const std::string& serial) const;
    // 接收线程只消费非阻塞通知；返回总线会话是否已经消失。
    bool interface_removed() noexcept;
    const std::vector<DmCanFrame>& take_frames();
    void set_reject_queue(CanRejectQueue* queue) noexcept { rejects_ = queue; }
    DmCanStats stats() const noexcept;
    bool healthy() const noexcept;
    bool removed() const noexcept { return verification_.load().state == LinkState::Removed; }
    // 仅控制线程读取 TX 回显。成功是驱动完成，不能代替设备使能反馈。
    bool poll_tx(int64_t now, int64_t hip_timeout, int64_t wheel_timeout) noexcept;
    unsigned pending(unsigned role) const noexcept { return windows_[role].size(); }
    bool has_pending() const noexcept { return pending(0) || pending(1); }
    bool tx_room(unsigned role, unsigned reserve = 0) noexcept;
    bool send_frame(int index, uint32_t id, const std::array<uint8_t, 8>& data,
                    bool fd, bool brs, uint8_t channel) noexcept;

private:
    enum class LinkState : uint32_t { Invalid, Valid, Pending, Removed };
    struct LinkVerification {
        uint32_t generation = 0;
        LinkState state = LinkState::Invalid;
    };
    static_assert(std::atomic<LinkVerification>::is_always_lock_free,
                  "SocketCAN health publication must not block the receiver");

    bool links_match() const noexcept;
    std::array<CanRxSnapshot, 2> sample_rx() const noexcept;
    void report_rx(const char* stage, const std::array<CanRxSnapshot, 2>& samples) const noexcept;
    void monitor_links(const std::string& serial);
    void stop_monitor();
    CanPair pair_;
    CanLinkEvents events_;
    unsigned hip_ = 0;
    std::array<SocketCan, 2> rx_, tx_;
    std::array<CanTxWindow, 2> windows_;
    bool drain_confirmations(unsigned role) noexcept;
    std::array<uint32_t, 2> drops_{};
    std::atomic<LinkVerification> verification_{};
    std::atomic<uint64_t> monitor_errors_{0};
    std::array<std::atomic<int64_t>, 2> last_motor_rx_{};
    std::atomic<unsigned> restarted_mask_{0};
    bool allow_restart_ = false;
    std::vector<DmCanFrame> frames_;
    CanRejectQueue* rejects_ = nullptr;
    DmCanStats counters_{};
    CanReceiveClock clock_;
    bool receive_one(unsigned role);
    std::mutex monitor_mutex_;
    std::condition_variable monitor_wait_;
    bool monitor_stopping_ = false;
    std::thread monitor_;
};
}
