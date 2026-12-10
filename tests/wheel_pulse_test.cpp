// 离线验证轮点动的期限、反馈检查和归零。
#include "runtime/wheel_pulse.hpp"
#include <vector>
#include <iostream>
#include <stdexcept>
using namespace direct::control;

namespace {
void check(bool value, const char* message) {
    if (!value)
        throw std::runtime_error(message);
}

struct Io : WheelPulseIo {
    int64_t time = 1000000000, last{-1};
    unsigned stage = 0, polls = 0;
    int fail_at = -1, stop_at = -1, stale_wheel = -1;
    bool no_feedback = false, foreign = false, log_failure = false, sdk_fault = false, throw_poll = false,
         late_poll = false;
    std::atomic<bool> stop{false};

    struct Tx {
        std::array<uint8_t, 8> bytes;
        unsigned phase;
        int64_t time, deadline;
    };

    std::vector<Tx> tx;

    int64_t now() const noexcept override {
        return time;
    }

    WheelPulseSample poll() override {
        ++polls;
        if (stage == 1 && throw_poll)
            throw std::runtime_error("injected poll failure");
        if (stage == 1 && late_poll)
            time += 6000000000LL;
        WheelPulseSample result;
        result.received_ns.fill(no_feedback ? -1 : time);
        if (stage == 1 && stale_wheel >= 0)
            result.received_ns[unsigned(stale_wheel)] = time - 200000001;
        result.foreign_control = foreign;
        result.log_ok = !log_failure;
        result.fault = sdk_fault;
        return result;
    }

    Status submit(const std::array<uint8_t, 8>& b, int64_t deadline) noexcept override {
        const bool zero = b == std::array<uint8_t, 8>{};
        if (!zero && (stop.load() || time >= deadline))
            return stop.load() ? Status::Stopped : Status::Idle;
        const auto i = int(tx.size());
        tx.push_back({b, stage, time, deadline});
        if (i == stop_at)
            stop = true;
        if (i == fail_at)
            return Status::TransportFault;
        return Status::Running;
    }

    void wait_until(int64_t n) noexcept override {
        time = n;
    }

    void phase(unsigned n) noexcept override {
        stage = n;
    }
};

unsigned nonzero(const Io& io) {
    unsigned count = 0;
    for (const auto& t : io.tx)
        count += t.bytes != std::array<uint8_t, 8>{};
    return count;
}

void zeros_last(const Io& io) {
    check(io.tx.size() >= 3, "missing zeros");
    for (auto i = io.tx.size() - 3; i < io.tx.size(); ++i)
        check(io.tx[i].bytes == std::array<uint8_t, 8>{}, "nonzero after withdrawal");
}
}

int main() {
    try {
        {
            Io io;
            auto r = run_wheel_pulse(io, {0.5f, 0.5f}, 5000000000LL, io.stop);
            check(r.ready && r.accepted == 5000 && r.zero_accepted == 3, "five-second 1kHz pulse");
            zeros_last(io);
            for (const auto& t : io.tx)
                if (t.phase == 1) {
                    check(t.time < t.deadline, "nonzero past duration");
                    check(t.bytes == std::array<uint8_t, 8>{0x06, 0xad, 0xf9, 0x53, 0, 0, 0, 0},
                          "dual wheel calibration/sign/slots changed");
                }
        }
        for (unsigned wheel = 0; wheel < 2; ++wheel) {
            Io io;
            io.stale_wheel = int(wheel);
            auto r = run_wheel_pulse(io, {0.5f, 0.5f}, 5000000000LL, io.stop);
            check(r.reason == Status::DjiTimeout && r.accepted == 0 && io.tx.empty(),
                  "stale wheel allowed a current command");
        }
        for (unsigned failure = 0; failure < 3; ++failure) {
            Io io;
            if (failure == 0)
                io.no_feedback = true;
            if (failure == 1)
                io.foreign = true;
            if (failure == 2)
                io.log_failure = true;
            auto r = run_wheel_pulse(io, {0.5f, 0.5f}, 5000000000LL, io.stop);
            check(!r.ready && io.tx.empty(), "startup failure sent CAN");
        }
        {
            Io io;
            io.fail_at = 2;
            auto r = run_wheel_pulse(io, {0.5f, 0.5f}, 5000000000LL, io.stop);
            check(r.reason == Status::TransportFault && nonzero(io) == 3 && r.zero_accepted == 3,
                  "failure did not stop and zero");
            zeros_last(io);
        }
        {
            Io io;
            io.stop_at = 2;
            auto r = run_wheel_pulse(io, {0.5f, 0.5f}, 5000000000LL, io.stop);
            check(r.reason == Status::Stopped && nonzero(io) == 3 && r.zero_accepted == 3,
                  "signal did not stop and zero");
            zeros_last(io);
        }
        {
            Io io;
            io.throw_poll = true;
            bool thrown = false;
            try {
                run_wheel_pulse(io, {0.5f, 0.5f}, 5000000000LL, io.stop);
            } catch (...) {
                thrown = true;
            }
            check(thrown && io.tx.empty(), "pre-send exception sent frames");
        }
        {
            Io io;
            io.late_poll = true;
            auto r = run_wheel_pulse(io, {0.5f, 0.5f}, 5000000000LL, io.stop);
            check(r.accepted == 0 && io.tx.empty(), "late poll sent an expired command");
        }
        {
            Io io;
            auto r = run_wheel_pulse(io, {0.5f, 0.5f}, 5000000000LL, io.stop, true);
            check(r.ready && io.tx.empty(), "check-only sent CAN");
        }
        std::cout
            << "PASS wheel pulse encoding, duration, per-wheel 200ms guards, startup faults, send failure, stop, exceptions and check-only\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
