// 只在新建的私有网络命名空间内运行。无权限或内核不支持 vcan 时向 CTest 报告跳过。
#include "socketcan.hpp"
#include <cstdlib>
#include <iostream>
#include <net/if.h>
#include <sched.h>
#include <stdexcept>
#include <unistd.h>

namespace {
void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

void exercise(const char* name, bool fd) {
    direct::SocketCan rx, tx;
    std::string error;
    const unsigned index = if_nametoindex(name);
    check(index && rx.open(name, error, fd, false, index) && tx.open(name, error, fd, true, index),
          "Cannot bind private CAN pair");
    direct::CanFrame message{};
    message.id = 0x321;
    check(tx.watch_transmit(&message.id, 1, error), "TX echo filter");
    message.can_fd = message.brs = fd;
    message.length = 8;
    message.data[7] = 0x75;
    check(tx.send(message, error), "vcan send");
    direct::CanFrame actual{};
    check(rx.receive(actual, 500, error) == 1, "vcan receive");
    check(actual.id == message.id && actual.length == 8 && actual.data[7] == 0x75 && actual.can_fd == fd &&
              actual.brs == fd && actual.local_echo && !actual.own_confirmation && actual.kernel_timestamp_valid,
          "vcan frame, timestamp or local echo mismatch");
    check(tx.receive(actual, 500, error) == 1 && actual.own_confirmation && actual.local_echo &&
          actual.id == message.id && actual.data[7] == 0x75 && actual.can_fd == fd && actual.brs == fd,
          "vcan TX confirmation mismatch");
    check(tx.receive(actual, 0, error) == 0, "duplicate TX confirmation");
}
}

int main() {
    if (unshare(CLONE_NEWNET) != 0) {
        std::cerr << "No private network namespace permission\n";
        return 77;
    }
    if (std::system("ip link add dev vcanhip type vcan && ip link add dev vcanwheel type vcan") != 0) {
        std::cerr << "iproute2 or vcan unavailable\n";
        return 77;
    }
    try {
        check(std::system("ip link set vcanhip mtu 72 up && ip link set vcanwheel mtu 16 up") == 0,
              "vcan setup failed");
        exercise("vcanhip", true);
        exercise("vcanwheel", false);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}
