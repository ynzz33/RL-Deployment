#pragma once
#include "io/spsc_queue.hpp"
#include "socketcan.hpp"

namespace direct::control {
// 仅单个 RX 线程写入。与有效帧分开，异常记录拥塞不阻塞 CAN 接收。
enum class CanRejectReason { Format, MissingTimestamp, InvalidTimestamp, ErrorFrame, Esi };
struct CanReject {
    CanFrame frame;
    unsigned role;
    CanRejectReason reason;
    uint64_t sequence;
};

class CanRejectQueue {
public:
    void push(const CanFrame& frame, unsigned role, CanRejectReason reason) noexcept {
        if (!events_.push({frame, role, reason, ++sequence_}))
            dropped_.fetch_add(1, std::memory_order_relaxed);
    }
    bool pop(CanReject& event) noexcept { return events_.pop(event); }
    uint64_t dropped() const noexcept { return dropped_.load(std::memory_order_relaxed); }

private:
    SpscQueue<CanReject, 1024> events_;
    uint64_t sequence_ = 0;
    std::atomic<uint64_t> dropped_{0};
};
}
