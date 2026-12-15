// 验证接收会话代次、失效和重连节拍。
#include "io/receive_epoch.hpp"
#include "io/serial/serial_recovery.hpp"
#include <stdexcept>
#include <iostream>
using namespace direct::control;

void check(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}

int main() {
    try {
        using namespace std::chrono_literals;
        constexpr int64_t deadline = 200000000, silence = 300000000LL;
        static_assert(recovery_timing::role_discovery == 4s && recovery_timing::readiness == 4s);
        static_assert(recovery_timing::healthy == 1s && recovery_timing::withdrawal_retry == 100ms);
        static_assert(recovery_timing::usb_probe == 200ms && SerialRecovery::retry_ns == 100000000);
        for (bool wait_first : {false, true}) {
            SerialRecovery recovery(deadline, wait_first);
            recovery.opened(0);
            check(!recovery.update(1, 1) && recovery.state() == ReceiveLinkState::Ready, "first acceptance");
            check(!recovery.update(1 + deadline, 1), "expired at exact boundary");
            check(recovery.update(2 + deadline, 1) && recovery.generation() == 1, "missed expiry");
            check(!recovery.update(silence, 1), "reopened early");
            check(recovery.update(silence + 1, 1) && recovery.retry_due(silence + 1),
                  "silence did not reopen after timeout plus one retry interval");
            int64_t finished = silence + 2;
            for (int i = 0; i < 6; ++i) {
                recovery.open_failed(finished);
                const auto retry = finished + recovery_timing::ns(100ms);
                check(!recovery.retry_due(retry - 1) && recovery.retry_due(retry), "wrong backoff deadline");
                finished = retry + 1234567; // 重试间隔从打开调用返回后起算。
            }
            recovery.opened(4100000000LL);
            check(!recovery.update(4199999999LL, 3000000000LL) &&
                  recovery.state() == ReceiveLinkState::WaitingValid, "old acknowledgement revived new session");
            check(!recovery.update(5100000000LL, 5100000000LL) &&
                  recovery.state() == ReceiveLinkState::Ready, "new data at deadline was discarded");
            recovery.disconnected(5200000000LL);
            check(!recovery.retry_due(5299999999LL) && recovery.retry_due(5300000000LL), "wrong disconnect retry");
            recovery.opened(5300000000LL);
            recovery.disconnected(5310000000LL);
            check(!recovery.retry_due(5409999999LL) && recovery.retry_due(5410000000LL),
                  "open followed by immediate read failure reset backoff");
            recovery.opened(5410000000LL);
            check(!recovery.update(5509999999LL, -1) && recovery.update(5510000000LL, -1),
                  "silent reopen must start its own interval");
        }
        SerialRecovery pairing(deadline, true), required(deadline, false);
        pairing.opened(0);
        required.opened(0);
        check(!pairing.update(9000000000LL, -1) && required.update(silence, -1),
              "first pairing and required sensor startup policies");
        SerialReadmission gate;
        gate.disconnect(100);
        gate.accepted(99, -1, deadline);
        gate.accepted(101, -1, deadline);
        gate.accepted(102 + deadline, 101, deadline);
        check(gate.pending(100), "gap in fresh stream qualified recovery");
        gate.accepted(102 + 2 * deadline, 102 + deadline, deadline);
        check(!gate.pending(100) && gate.pending(103 + 2 * deadline), "later disconnect reused prior stability");
        ReceiveEpoch epoch;
        check(epoch.state() == ReceiveLinkState::WaitingValid, "open is not valid feedback");
        epoch.valid(100);
        check(!epoch.expire(200000100, 200000000), "200ms boundary changed");
        check(epoch.expire(200000101, 200000000) && epoch.generation() == 1,
              "gap must change generation once");
        check(!epoch.expire(900000000, 200000000) && epoch.generation() == 1,
              "waiting stream must not churn generation");
        check(!epoch.retry_due(900000000), "protocol silence must not repeatedly reopen a healthy tty");
        epoch.valid(900000001);
        check(epoch.state() == ReceiveLinkState::Ready, "new valid frame restores receiver");
        epoch.disconnected(1000000000);
        check(epoch.generation() == 2, "real disconnect creates new receive epoch");
        check(!epoch.retry_due(1049999999) && epoch.retry_due(1050000000), "initial delay must be 50 ms");
        epoch.reopened(false, 1050000000);
        check(!epoch.retry_due(1099999999) && epoch.retry_due(1100000000), "first failed open retry");
        epoch.reopened(true, 3000000000);
        check(epoch.state() == ReceiveLinkState::WaitingValid, "reopened tty must wait for a valid frame");
        epoch.valid(3000000001);
        check(epoch.state() == ReceiveLinkState::Ready && epoch.generation() == 2,
              "recovery must not reuse old generation");
        std::cout << "PASS receive epochs, 200ms boundary, quiet gaps, bounded reopen and wait-for-valid\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
