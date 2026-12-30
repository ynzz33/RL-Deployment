#pragma once
#include "runtime/control_loop.hpp"
#include "io/spsc_queue.hpp"
#include <atomic>
#include <functional>
#include <thread>
#include <type_traits>
#include <memory>
#include "recording_stats.hpp"

namespace direct::control {
// 按主循环单调时钟计时。控制代次、模式、输出许可和过程切换均不切断记录。
class ControlLogWindow {
public:
    bool update(const TickResult& tick) noexcept {
        if (tick.command.operator_enabled || tick.command.prearm_only || tick.enable_requested ||
            tick.permit || tick.policy_requested || tick.status == Status::WaitingPolicy) {
            active_ = true;
            idle_since_ns_ = -1;
        } else if (active_) {
            if (idle_since_ns_ < 0 || tick.now_ns < idle_since_ns_)
                idle_since_ns_ = tick.now_ns;
            if (tick.now_ns - idle_since_ns_ >= tail_ns)
                active_ = false;
        }
        return active_;
    }

private:
    static constexpr int64_t tail_ns = 60'000'000'000LL;
    int64_t idle_since_ns_ = -1;
    bool active_ = false;
};

class AsyncRecorder {
public:
    using Writer = std::function<void(const ControlRecord&)>;
    // 1 kHz 下可缓存约 4.1 秒，覆盖曾测得的 788 ms 写线程停顿。
    static constexpr std::size_t queue_capacity = 4096;
    explicit AsyncRecorder(Writer writer);
    ~AsyncRecorder();
    // 控制线程提交 record；满队列时计入丢失，不阻塞控制线程。
    void enqueue(const ControlRecord& record) noexcept;
    // 序号 0 不计入 CSV。空记录为刷新边界，含接收状态的记录只写待机诊断。
    bool pause() noexcept { return queue_->push(ControlRecord{}); }
    bool standby(const ControlRecord& record) noexcept {
        return !record.log_sequence && record.receiver.valid && queue_->push(record);
    }
    // 生产者停止后调用；排空已入队记录，再等待日志线程结束。
    void stop();

    uint64_t dropped() const {
        return dropped_.load();
    }

    uint64_t write_errors() const {
        return errors_.load();
    }

    // 返回尝试、接受、写入、拒绝及丢失计数快照。
    RecordingStats stats() const noexcept;

private:
    void run();
    Writer writer_;
    using Queue = SpscQueue<ControlRecord, queue_capacity>;
    std::unique_ptr<Queue> queue_; // 启动时预分配，不占控制线程栈。
    std::atomic<bool> stopping_{false};
    std::atomic<uint64_t> dropped_{0}, errors_{0};
    std::atomic<uint64_t> attempted_{0}, accepted_{0}, written_{0}, rejected_{0};
    std::thread thread_;
};
}
