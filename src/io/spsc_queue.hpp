#pragma once

#include <array>
#include <atomic>
#include <cstddef>

namespace direct::control {

// 单生产者、单消费者。入队不分配内存、不加互斥锁。
template <class T, std::size_t Capacity> class SpscQueue {
    static_assert(Capacity > 0);

public:
    // 将 item 入队，队列满返回 false。
    bool push(const T& item) {
        return push_prepared(item, [](T&) {
        });
    }

    // 复制 item 后调用 prepare 补齐元数据，再发布槽位；队列满返回 false。
    template <class Prepare> bool push_prepared(const T& item, Prepare prepare) {
        const auto head = head_.load(std::memory_order_relaxed);
        const auto next = (head + 1) % (Capacity + 1);
        if (next == tail_.load(std::memory_order_acquire))
            return false;
        data_[head] = item;
        prepare(data_[head]); // 发布队列槽位前补齐元数据。
        head_.store(next, std::memory_order_release);
        return true;
    }

    // 取出最早记录写入 item，空队列返回 false。
    bool pop(T& item) {
        const auto tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire))
            return false;
        item = data_[tail];
        tail_.store((tail + 1) % (Capacity + 1), std::memory_order_release);
        return true;
    }

private:
    std::array<T, Capacity + 1> data_{};
    alignas(64) std::atomic<std::size_t> head_{0};
    alignas(64) std::atomic<std::size_t> tail_{0};
};
}
