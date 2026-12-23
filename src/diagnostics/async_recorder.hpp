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
// 仅实际进入 RL 后记录。保留策略等待及故障发生拍，不重复记录锁定期间。
inline bool rl_log_tick(const TickResult& tick, bool recording) noexcept {
    return tick.mode == Mode::Rl &&
           (tick.permit || tick.policy_requested || tick.status == Status::WaitingPolicy ||
            (recording && tick.fault_latched));
}

class AsyncRecorder {
public:
    using Writer = std::function<void(const ControlRecord&)>;
    // 1 kHz 下可缓存约 4.1 秒，覆盖曾测得的 788 ms 写线程停顿。
    static constexpr std::size_t queue_capacity = 4096;
    explicit AsyncRecorder(Writer writer);
    ~AsyncRecorder();
    // 控制线程提交 record；满队列时计入丢失，不阻塞控制线程。
    void enqueue(const ControlRecord& record) noexcept;
    // 仅投递刷新边界；序号从 1 开始，0 保留给不落盘的边界。
    bool pause() noexcept { return queue_->push(ControlRecord{}); }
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
