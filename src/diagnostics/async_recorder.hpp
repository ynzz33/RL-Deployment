#pragma once
#include "runtime/control_loop.hpp"
#include <array>
#include <atomic>
#include <functional>
#include <thread>

namespace direct::control {
// One control-thread producer, one log-thread consumer. No allocation or mutex on push.
template<class T, std::size_t Capacity> class SpscQueue {
    static_assert(Capacity > 0);
public:
    bool push(const T& item) {
        const auto head = head_.load(std::memory_order_relaxed);
        const auto next = (head + 1) % (Capacity + 1);
        if (next == tail_.load(std::memory_order_acquire)) return false;
        data_[head] = item;
        head_.store(next, std::memory_order_release);
        return true;
    }
    bool pop(T& item) {
        const auto tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) return false;
        item = data_[tail];
        tail_.store((tail + 1) % (Capacity + 1), std::memory_order_release);
        return true;
    }
private:
    std::array<T, Capacity + 1> data_{};
    alignas(64) std::atomic<std::size_t> head_{0};
    alignas(64) std::atomic<std::size_t> tail_{0};
};
class AsyncRecorder {
public:
    using Writer = std::function<void(const ControlRecord&)>;
    explicit AsyncRecorder(Writer writer);
    ~AsyncRecorder();
    void enqueue(const ControlRecord& record);
    // Call after the producer has stopped. Drains queued records before joining.
    void stop();
    uint64_t dropped() const { return dropped_.load(); }
    uint64_t write_errors() const { return errors_.load(); }
private:
    void run();
    Writer writer_;
    SpscQueue<ControlRecord, 128> queue_;
    std::atomic<bool> stopping_{false};
    std::atomic<uint64_t> dropped_{0}, errors_{0};
    std::thread thread_;
};
}
