// 将控制记录移交后台写入，统计拒绝、丢失和写入错误。
#include "async_recorder.hpp"
#include <chrono>
#include <stdexcept>
#include <utility>

namespace direct::control {
AsyncRecorder::AsyncRecorder(Writer writer)
    : writer_(std::move(writer)), queue_(std::make_unique<Queue>()) {
    if (!writer_)
        throw std::invalid_argument("A log writer is required");
    thread_ = std::thread(&AsyncRecorder::run, this);
}

AsyncRecorder::~AsyncRecorder() {
    stop();
}

void AsyncRecorder::enqueue(const ControlRecord& record) noexcept {
    static_assert(std::is_nothrow_copy_assignable<ControlRecord>::value,
                  "Control records must not allocate or throw on enqueue");
    const auto enqueue_begin = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch())
                                   .count();
    const auto sequence = attempted_.fetch_add(1, std::memory_order_relaxed) + 1;
    if (stopping_.load(std::memory_order_acquire)) {
        ++rejected_;
        ++dropped_;
        return;
    }
    auto copy = record;
    copy.log_sequence = sequence;
    copy.log_dropped_before = dropped_.load(std::memory_order_relaxed);
    copy.timing.enqueue_begin_ns = enqueue_begin;
    const bool accepted = queue_->push_prepared(copy, [](ControlRecord& slot) {
        slot.timing.enqueued_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                      std::chrono::steady_clock::now().time_since_epoch())
                                      .count();
    });
    if (!accepted)
        dropped_.fetch_add(1, std::memory_order_relaxed);
    else
        accepted_.fetch_add(1, std::memory_order_relaxed);
}

RecordingStats AsyncRecorder::stats() const noexcept {
    return {attempted_.load(),
            accepted_.load(),
            written_.load(),
            dropped_.load(),
            errors_.load(),
            rejected_.load()};
}

void AsyncRecorder::stop() {
    stopping_.store(true, std::memory_order_release);
    if (thread_.joinable())
        thread_.join();
}

void AsyncRecorder::run() {
    ControlRecord record{};
    for (;;) {
        if (queue_->pop(record)) {
            record.timing.dequeued_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                            std::chrono::steady_clock::now().time_since_epoch())
                                            .count();
            try {
                writer_(record);
                if (record.log_sequence != 0)
                    ++written_;
            } catch (...) {
                errors_.fetch_add(1, std::memory_order_relaxed);
            }
        } else if (stopping_.load(std::memory_order_acquire)) {
            if (!queue_->pop(record))
                return;
            record.timing.dequeued_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                            std::chrono::steady_clock::now().time_since_epoch())
                                            .count();
            try {
                writer_(record);
                if (record.log_sequence != 0)
                    ++written_;
            } catch (...) {
                errors_.fetch_add(1, std::memory_order_relaxed);
            }
        } else
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
}
