#pragma once
#include "serial_recovery.hpp"
#include "dr16.hpp"
#include "io/spsc_queue.hpp"
#include "io/usb_roles.hpp"
#include "serial.hpp"
#include <atomic>
#include <chrono>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>

namespace direct::control {

struct SerialEndpoint {
    std::string path;
    unsigned baud;
    bool even_parity;
    int64_t timeout_ns;
    DeviceFaultSource fault;
    UsbRole UsbRoles::*role;
    bool wait_first; // 允许发射机晚开；已有有效数据后两路执行同样的停更策略。
};

// 直连入口每个实例拥有独立的端口、协议解析器、线程和队列。控制线程只消费事件。
template <class Decoder, class Sample> class SerialReceiver {
    struct Frame {
        Sample sample{};
        int64_t stamp = -1;
        uint64_t generation = 0;
    };
    static int64_t now_ns() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }

public:
    explicit SerialReceiver(SerialEndpoint endpoint)
        : config(std::move(endpoint)), recovery_(config.timeout_ns, config.wait_first) {}

    const SerialEndpoint config;
    Serial port;
    std::atomic<bool> open_failed{false};
    std::atomic<ReceiveLinkState> state{ReceiveLinkState::WaitingValid};
    std::atomic<uint64_t> generation{0}, reopens{0}, errors{0};
    std::atomic<uint64_t> probe_requested{0}, probe_timed_out{0};
    std::atomic<uint64_t> paired_timeout_generation{0};

    SerialRxDiagnostics diagnostics() const noexcept {
        return {bytes_.load(), last_byte_ns_.load(), decoded_.load(), decode_errors_.load(),
                sync_skips_.load(), accepted_.load(), rejected_.load(), drops_.load(), open_failures_.load(),
                crc_errors_.load(), invalid_payloads_.load(), dr16_loss_windows_.load()};
    }

    // 由设备管理器完成初次绑定后启动；退出先停线程，再关闭对应设备。
    template <class Stop, class Open, class Probe, class Fail>
    void start(Stop stop, Open open, Probe probe, Fail fail) {
        recovery_.opened(now_ns());
        worker_ = std::thread([this, stop, open, probe, fail] {
            try {
                while (!stop()) {
                    poll(open, probe, fail);
                    std::this_thread::sleep_for(std::chrono::microseconds(200));
                }
            } catch (...) {
                fail(DeviceFaultSource::ReceiverException);
            }
        });
    }

    void join() {
        if (worker_.joinable())
            worker_.join();
    }

    // 只由控制线程调用。代次切换独立于队列容量，旧代次样本不能刷新有效期。
    template <class Invalidate, class Reopened, class Accept>
    void consume(Invalidate invalidate, Reopened reopened, Accept accept) {
        const auto sync = [&] {
            const auto lost = disconnected_ns_.load();
            if (lost != admission_.disconnected_ns) {
                admission_.disconnect(lost);
                invalidate();
            }
            const auto current = generation.load();
            if (current != consumed_generation_) {
                invalidate();
                admission_.invalidate();
                consumed_generation_ = current;
            }
            const auto opened = opened_generation_.load();
            if (opened > consumed_open_ && opened == consumed_generation_) {
                reopened();
                consumed_open_ = opened;
            }
        };
        sync();
        Frame frame;
        for (unsigned n = 0; n < 512 && queue_.pop(frame); ++n) {
            if (frame.generation != consumed_generation_ || frame.generation != generation.load() ||
                consumed_open_ != opened_generation_.load())
                sync();
            if (frame.generation != consumed_generation_ || frame.stamp <= admission_.disconnected_ns) {
                ++rejected_;
                continue;
            }
            if (accept(frame.sample, frame.stamp)) {
                ++accepted_;
                const auto previous = accepted_ns_.exchange(frame.stamp);
                admission_.accepted(frame.stamp, previous, config.timeout_ns);
            } else
                ++rejected_;
        }
        sync();
    }

    bool pending() const noexcept { return admission_.pending(disconnected_ns_.load()); }
    int64_t ready_ns() const noexcept { return admission_.ready_ns; }

private:
    void publish() {
        generation.store(recovery_.generation());
        state.store(recovery_.state());
    }

    template <class Open, class Probe, class Fail>
    void poll(const Open& open, const Probe& probe, const Fail& fail) {
        const auto now = now_ns();
        std::string error;
        if (recovery_.state() == ReceiveLinkState::Disconnected) {
            const auto gen = recovery_.generation();
            const bool probing = probe_requested.load() == gen;
            if (probing && probe_checked_ != gen) {
                probe_checked_ = gen;
                if (probe()) {
                    // 单路重试可能先于另一条探测完成。仅在同一代次、双路仍断开时短暂保留结果。
                    probe_hold_until_ = now_ns() + recovery_timing::ns(recovery_timing::retry_max);
                    probe_timed_out.store(gen);
                }
                return;
            }
            if (probing && probe_timed_out.load() == gen) {
                // 两路都超时才保留到下一次 CAN 撤出重试；单路不能据此延长自身退避。
                const auto extra = paired_timeout_generation.load() == gen
                                     ? recovery_timing::ns(recovery_timing::withdrawal_retry) : 0;
                if (now < probe_hold_until_ + extra)
                    return;
            }
            if (!recovery_.retry_due(now))
                return;
            probe_timed_out.store(0);
            ++reopens;
            if (open(error)) {
                recovery_.opened(now_ns());
                opened_generation_.store(gen);
            } else {
                ++open_failures_;
                recovery_.open_failed(now_ns());
            }
            publish();
            return;
        }

        if (recovery_.update(now, accepted_ns_.load())) {
            decoder_.reset();
            publish();
            if (recovery_.state() == ReceiveLinkState::Disconnected) {
                port.close();
                return;
            }
        }
        uint8_t bytes[512];
        const auto count = port.read(bytes, sizeof bytes, 0, error);
        if (count < 0) {
            const auto lost = now_ns();
            disconnected_ns_.store(lost);
            fail(config.fault);
            ++errors;
            recovery_.disconnected(lost);
            decoder_.reset();
            publish();
            port.close();
            return;
        }
        if (count > 0) {
            const auto stamp = now_ns();
            last_byte_ns_.store(stamp);
            bytes_.fetch_add(static_cast<uint64_t>(count));
            decoder_.feed(bytes, std::size_t(count), [&](const Sample& sample) {
                ++decoded_;
                if (!queue_.push(Frame{sample, stamp, recovery_.generation()})) {
                    ++drops_;
                    fail(DeviceFaultSource::Queue);
                }
            });
            if constexpr (std::is_same_v<Decoder, Dr16>)
                dr16_loss_windows_.store(decoder_.loss_windows());
            decode_errors_.store(decoder_.decode_errors());
            crc_errors_.store(decoder_.crc_errors());
            invalid_payloads_.store(decoder_.decode_errors() - decoder_.crc_errors());
            sync_skips_.store(decoder_.sync_skips());
        }
        if (state.load() != recovery_.state())
            publish();
    }

    Decoder decoder_;
    SerialRecovery recovery_;
    SpscQueue<Frame, 512> queue_;
    std::thread worker_;
    std::atomic<int64_t> accepted_ns_{-1}, disconnected_ns_{-1};
    std::atomic<int64_t> last_byte_ns_{-1};
    std::atomic<uint64_t> bytes_{0}, decoded_{0}, decode_errors_{0}, sync_skips_{0};
    std::atomic<uint64_t> crc_errors_{0}, invalid_payloads_{0};
    std::atomic<uint64_t> dr16_loss_windows_{0};
    std::atomic<uint64_t> accepted_{0}, rejected_{0}, drops_{0}, open_failures_{0};
    std::atomic<uint64_t> opened_generation_{0};
    uint64_t probe_checked_ = 0;
    int64_t probe_hold_until_ = -1;
    // 以下字段仅由控制线程读写。
    SerialReadmission admission_;
    uint64_t consumed_generation_ = 0, consumed_open_ = 0;
};
}
