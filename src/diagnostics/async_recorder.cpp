#include "async_recorder.hpp"
#include <chrono>
#include <stdexcept>
#include <utility>

namespace direct::control {
AsyncRecorder::AsyncRecorder(Writer writer) : writer_(std::move(writer)) {
    if (!writer_) throw std::invalid_argument("A log writer is required");
    thread_ = std::thread(&AsyncRecorder::run, this);
}
AsyncRecorder::~AsyncRecorder() { stop(); }
void AsyncRecorder::enqueue(const ControlRecord& record) {
    if (!queue_.push(record)) dropped_.fetch_add(1, std::memory_order_relaxed);
}
void AsyncRecorder::stop() {
    stopping_.store(true, std::memory_order_release);
    if (thread_.joinable()) thread_.join();
}
void AsyncRecorder::run() {
    ControlRecord record{};
    for (;;) {
        if (queue_.pop(record)) {
            try { writer_(record); } catch (...) { errors_.fetch_add(1, std::memory_order_relaxed); }
        } else if (stopping_.load(std::memory_order_acquire)) {
            if (!queue_.pop(record)) return;
            try { writer_(record); } catch (...) { errors_.fetch_add(1, std::memory_order_relaxed); }
        } else std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
}
