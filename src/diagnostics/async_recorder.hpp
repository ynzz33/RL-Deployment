#pragma once
#include "runtime/control_loop.hpp"
#include "io/spsc_queue.hpp"
#include <atomic>
#include <functional>
#include <thread>
#include <type_traits>
#include "recording_stats.hpp"

namespace direct::control {
class AsyncRecorder {
public:
    using Writer = std::function<void(const ControlRecord&)>;
    explicit AsyncRecorder(Writer writer);
    ~AsyncRecorder();
    // 控制线程提交 record；满队列时计入丢失，不阻塞控制线程。
    void enqueue(const ControlRecord& record) noexcept;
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
    SpscQueue<ControlRecord, 128> queue_;
    std::atomic<bool> stopping_{false};
    std::atomic<uint64_t> dropped_{0}, errors_{0};
    std::atomic<uint64_t> attempted_{0}, accepted_{0}, written_{0}, rejected_{0};
    std::thread thread_;
};
}
