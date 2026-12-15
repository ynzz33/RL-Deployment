#pragma once
#include "io/recovery_timing.hpp"
#include "io/usb_roles.hpp"
#include <algorithm>
#include <stdexcept>

namespace direct::control {

// 常驻服务每 4 s 报告缺失原因，在同一进程内继续等待。手动检查仍有截止时间。
template <class Discover, class Stop, class Now, class Sleep, class Report>
bool wait_for_usb_roles(UsbRoles& result, bool managed, Discover discover, Stop stopped,
                        Now now, Sleep sleep_until, Report report) {
    auto deadline = now() + recovery_timing::role_discovery;
    recovery_timing::RetryBackoff retry;
    while (!stopped()) {
        try {
            result = discover();
            return !stopped();
        } catch (const std::runtime_error& error) {
            if (stopped())
                return false;
            const auto current = now();
            if (current >= deadline) {
                if (!managed)
                    throw;
                report(error.what());
                deadline = current + recovery_timing::role_discovery;
            }
            sleep_until(std::min(deadline, current + retry.delay()));
            retry.advance();
        }
    }
    return false;
}
}
