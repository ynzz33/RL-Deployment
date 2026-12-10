#pragma once

#include "io/receive_epoch.hpp"
#include "io/spsc_queue.hpp"
#include "serial.hpp"

#include <atomic>
#include <chrono>
#include <functional>
#include <string>
#include <thread>
#include <utility>

namespace direct::control {

inline int64_t serial_monotonic_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct SerialLaneConfig {
    std::string path;
    unsigned baud = 0;
    bool even_parity = false;
    int64_t feedback_timeout_ns = 0;
};

template <class Sample> struct SerialLaneEvent {
    enum class Kind { Reset, Frame } kind = Kind::Reset;
    Sample sample{};
    uint64_t generation = 0;
    int64_t received_ns = 0;
    // 本次打开前观察到节点的时刻；仅该次打开收到的第一帧带此值。
    int64_t node_seen_ns = -1;
};

struct SerialLaneStats {
    ReceiveLinkState state;
    uint64_t attempts, open_errors, read_errors, dropped;
    bool worker_failed;
};

// 每个工作线程独占自己的串口、解析器和发送队列。消费端每路只有一个读取者。
template <class Decoder, class Sample, class Port = direct::Serial> class SerialReceiveLane {
public:
    using Event = SerialLaneEvent<Sample>;
    // 空字符串表示节点不存在。标识变化表示旧节点已被替换。
    using Identify = std::function<std::string(const std::string&)>;

    SerialReceiveLane(SerialLaneConfig config, Identify identify)
        : config_(std::move(config)), identify_(std::move(identify)),
          thread_(&SerialReceiveLane::run, this) {}

    ~SerialReceiveLane() {
        stop_ = true;
        thread_.join();
    }

    bool pop(Event& event) { return queue_.pop(event); }

    SerialLaneStats stats() const {
        return {state_.load(), attempts_.load(), open_errors_.load(), read_errors_.load(),
                dropped_.load(), worker_failed_.load()};
    }

private:
    bool offer(const Event& event) {
        if (queue_.push(event))
            return true;
        ++dropped_;
        return false;
    }

    void run() noexcept {
        try {
            Port port;
            Decoder decoder;
            ReceiveEpoch epoch;
            std::string node, error;
            int64_t next_poll = 0;
            int64_t first_frame_origin = -1;
            unsigned failures_on_node = 0;
            epoch.disconnected(serial_monotonic_ns());
            state_ = epoch.state();

            const auto invalidate = [&] {
                decoder.reset();
                Event reset{};
                reset.generation = epoch.generation();
                offer(reset);
                state_ = epoch.state();
            };

            while (!stop_.load()) {
                const auto now = serial_monotonic_ns();
                if (epoch.state() == ReceiveLinkState::Disconnected) {
                    if (now >= next_poll) {
                        next_poll = now + 10000000; // 仅断开时每 10 ms 检查设备节点。
                        auto current = identify_(config_.path);
                        const bool appeared = current != node;
                        if (appeared) {
                            node = std::move(current);
                            failures_on_node = 0;
                        }
                        if (!node.empty() && (appeared || (failures_on_node < 2 && epoch.retry_due(now)))) {
                            ++attempts_;
                            bool opened = port.open(config_.path, config_.baud, config_.even_parity, error);
                            if (opened && identify_(config_.path) != node) {
                                port.close();
                                opened = false;
                            }
                            epoch.reopened(opened, serial_monotonic_ns());
                            if (opened) {
                                failures_on_node = 0;
                                first_frame_origin = now;
                            } else {
                                ++failures_on_node;
                                ++open_errors_;
                            }
                            state_ = epoch.state();
                        }
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                    continue;
                }

                if (epoch.expire(now, config_.feedback_timeout_ns))
                    invalidate();
                uint8_t bytes[512];
                const auto count = port.read(bytes, sizeof bytes, 0, error);
                if (count < 0) {
                    ++read_errors_;
                    epoch.disconnected(serial_monotonic_ns());
                    invalidate();
                    port.close();
                    continue;
                }
                if (count > 0) {
                    const auto received = serial_monotonic_ns();
                    decoder.feed(bytes, static_cast<std::size_t>(count), [&](const Sample& sample) {
                        epoch.valid(received);
                        if (offer(Event{Event::Kind::Frame, sample, epoch.generation(), received, first_frame_origin}))
                            first_frame_origin = -1;
                        state_ = epoch.state();
                    });
                }
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        } catch (...) {
            state_ = ReceiveLinkState::Disconnected;
            worker_failed_ = true;
        }
    }

    SerialLaneConfig config_;
    Identify identify_;
    SpscQueue<Event, 512> queue_;
    std::atomic<ReceiveLinkState> state_{ReceiveLinkState::Disconnected};
    std::atomic<uint64_t> attempts_{0}, open_errors_{0}, read_errors_{0}, dropped_{0};
    std::atomic<bool> stop_{false}, worker_failed_{false};
    std::thread thread_;
};
}
