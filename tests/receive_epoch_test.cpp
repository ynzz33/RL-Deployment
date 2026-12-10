// 验证接收会话代次、失效和重连节拍。
#include "io/receive_epoch.hpp"
#include <stdexcept>
#include <iostream>
using namespace direct::control;

void check(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}

int main() {
    try {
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
        check(!epoch.retry_due(1999999999) && epoch.retry_due(2000000000), "reopen cadence must be bounded");
        epoch.reopened(false, 2000000000);
        check(!epoch.retry_due(2000000001), "failed reopen must not spin");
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
