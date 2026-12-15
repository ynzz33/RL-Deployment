// 以可控系统调用替身运行真实串口/CAN 传输源码，不打开真实设备。
#include "posix_api.hpp"
#include "serial.hpp"
#include "socketcan.hpp"
#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
struct Model {
    int opens = 0, closes = 0, sockets = 0, sends = 0, reads = 0, flushes = 0, socket_type = 0,
        open_flags = 0;
    int mtu = CANFD_MTU, poll_result = 1, poll_error = 0, read_error = 0, send_error = 0, fail_option = -1;
    short events = POLLIN;
    bool bad_interface = false, fail_socket = false, fail_bind = false, corrupt_settings = false,
         timestamp = false, drops = false, tx_filter = false;
    unsigned long fail_ioctl = 0;
    unsigned forced_baud = 0;
    int message_flags = 0;
    ssize_t forced_send = -1;
    termios2 terminal{};
    std::vector<uint8_t> packet, serial_data, last_sent;
} model;

void check(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}

template <class Frame> void packet(const Frame& frame) {
    model.packet.resize(sizeof frame);
    std::memcpy(model.packet.data(), &frame, sizeof frame);
}
}

extern "C" {
int open(const char*, int flags, ...) {
    ++model.opens;
    model.open_flags = flags;
    return 10;
}

int close(int) {
    ++model.closes;
    return 0;
}

int flock(int, int) {
    return 0;
}

unsigned if_nametoindex(const char*) {
    if (model.bad_interface) {
        errno = ENODEV;
        return 0;
    }
    return 3;
}

int socket(int, int type, int) {
    ++model.sockets;
    model.socket_type = type;
    if (model.fail_socket) {
        errno = ENODEV;
        return -1;
    }
    return 10;
}

int bind(int, const sockaddr*, socklen_t) {
    if (model.fail_bind) {
        errno = EIO;
        return -1;
    }
    return 0;
}

int setsockopt(int, int level, int option, const void* value, socklen_t length) {
    if (level == SOL_CAN_RAW && option == CAN_RAW_FILTER)
        model.tx_filter = !value && !length;
    if (option == model.fail_option) {
        errno = EOPNOTSUPP;
        return -1;
    }
    return 0;
}

int ioctl(int, unsigned long operation, ...) {
    if (operation == model.fail_ioctl) {
        errno = EIO;
        return -1;
    }
    if (operation == TIOCEXCL)
        return 0;
    if (operation == TCFLSH) {
        ++model.flushes;
        return 0;
    }
    va_list args;
    va_start(args, operation);
    void* value = va_arg(args, void*);
    va_end(args);
    if (operation == SIOCGIFMTU)
        static_cast<ifreq*>(value)->ifr_mtu = model.mtu;
    else if (operation == TCSETS2)
        model.terminal = *static_cast<termios2*>(value);
    else if (operation == TCGETS2) {
        *static_cast<termios2*>(value) = model.terminal;
        if (model.forced_baud && model.terminal.c_ispeed) {
            auto* actual = static_cast<termios2*>(value);
            actual->c_ispeed = actual->c_ospeed = model.forced_baud;
        }
        if (model.corrupt_settings && model.terminal.c_ispeed)
            static_cast<termios2*>(value)->c_ispeed = 42;
    }
    return 0;
}

int poll(pollfd* descriptor, unsigned long, int) {
    if (model.poll_error) {
        errno = model.poll_error;
        return -1;
    }
    descriptor->revents = model.events;
    return model.poll_result;
}

ssize_t read(int, void* destination, std::size_t size) {
    ++model.reads;
    if (model.read_error) {
        errno = model.read_error;
        return -1;
    }
    const auto count = std::min(size, model.serial_data.size());
    std::memcpy(destination, model.serial_data.data(), count);
    model.serial_data.erase(model.serial_data.begin(), model.serial_data.begin() + count);
    return ssize_t(count);
}

ssize_t recvmsg(int, msghdr* message, int flags) {
    check(flags & MSG_DONTWAIT, "receive must not block after poll");
    if (model.read_error) {
        errno = model.read_error;
        return -1;
    }
    const auto count = std::min(model.packet.size(), message->msg_iov->iov_len);
    std::memcpy(message->msg_iov->iov_base, model.packet.data(), count);
    message->msg_flags = model.message_flags;
    auto* next = static_cast<unsigned char*>(message->msg_control);
    std::size_t size = 0;
    if (model.timestamp) {
        auto* h = reinterpret_cast<cmsghdr*>(next);
        h->cmsg_len = CMSG_LEN(sizeof(timespec));
        h->cmsg_level = SOL_SOCKET;
        h->cmsg_type = SCM_TIMESTAMPNS;
        const timespec time{1, 30};
        std::memcpy(CMSG_DATA(h), &time, sizeof time);
        size += CMSG_SPACE(sizeof time);
        next += CMSG_SPACE(sizeof time);
    }
    if (model.drops) {
        auto* h = reinterpret_cast<cmsghdr*>(next);
        h->cmsg_len = CMSG_LEN(sizeof(uint32_t));
        h->cmsg_level = SOL_SOCKET;
        h->cmsg_type = SO_RXQ_OVFL;
        const uint32_t dropped = 9;
        std::memcpy(CMSG_DATA(h), &dropped, sizeof dropped);
        size += CMSG_SPACE(sizeof dropped);
    }
    message->msg_controllen = size;
    return ssize_t(model.packet.size());
}

ssize_t send(int, const void* data, std::size_t size, int flags) {
    check(flags & MSG_DONTWAIT, "send must be nonblocking");
    ++model.sends;
    const auto* bytes = static_cast<const uint8_t*>(data);
    model.last_sent.assign(bytes, bytes + size);
    if (model.send_error) {
        errno = model.send_error;
        return -1;
    }
    return model.forced_send >= 0 ? model.forced_send : ssize_t(size);
}
}

namespace {
void serial_cases() {
    model = {};
    std::string error;
    {
        direct::Serial serial;
        model.forced_baud = 923076;
        check(!serial.open("test", 921600, false, error), "unbound port accepted CP2102N readback");
        check(!serial.open("test", 100000, true, error), "RC accepted CP2102N readback");
    }
    model = {};
    uint8_t buffer[8]{};
    {
        direct::Serial serial;
        check(serial.read(buffer, sizeof buffer, 0, error) == -1 &&
                  error.find("before open") != std::string::npos,
              "closed serial read must fail, not timeout");
        check(!serial.open("", 921600, false, error) && !model.opens, "empty serial path must not reach OS");
        check(!serial.open("test", 0, false, error) && !model.opens, "zero baud must not reach OS");
        check(serial.open("test", 921600, false, error) && error.empty() && model.flushes == 1,
              "serial setup must flush old input");
        check(model.open_flags & O_NONBLOCK, "serial must retain nonblocking mode");
        check(model.terminal.c_ispeed == 921600 && !(model.terminal.c_cflag & PARENB),
              "IMU baud/parity changed");
        model.serial_data = {0x5a, 0xa5};
        check(serial.read(buffer, sizeof buffer, 0, error) == 2 && buffer[1] == 0xa5,
              "short serial reads must retain exact bytes");
        model.read_error = EAGAIN;
        error = "old error";
        check(serial.read(buffer, sizeof buffer, 0, error) == 0 && error.empty(),
              "EAGAIN is not a disconnect");
        model.read_error = 0;
        model.poll_error = EINTR;
        check(serial.read(buffer, sizeof buffer, 0, error) == 0, "signal interruption is not disconnect");
        model.poll_error = 0;
        model.events = POLLHUP;
        check(serial.read(buffer, sizeof buffer, 0, error) == -1, "hangup must fail");
        check(serial.read(nullptr, 1, 0, error) == -1, "null serial buffer must fail before OS read");
        serial.close();
        serial.close();
        check(model.closes == 1, "serial close must be idempotent");
    }
    model = {};
    {
        direct::Serial serial;
        model.fail_ioctl = TCSETS2;
        check(!serial.open("test", 921600, false, error) && model.closes == 1 &&
                  error.find("TCSETS2") != std::string::npos,
              "setup failure must close and retain failing operation");
    }
    model = {};
    {
        direct::Serial serial;
        model.corrupt_settings = true;
        check(!serial.open("test", 100000, true, error) && model.closes == 1,
              "driver readback mismatch must reject and close");
    }
    model = {};
    {
        direct::Serial serial;
        check(serial.open("test", 100000, true, error), "RC open failed");
        check((model.terminal.c_cflag & PARENB) && !(model.terminal.c_cflag & PARODD),
              "RC even parity changed");
    }
}

void open_cases() {
    std::string error;
    model = {};
    {
        direct::SocketCan tx;
        check(!tx.open("test", error, false, true, 44) && !model.sockets, "stale ifindex accepted");
        check(tx.open("test", error, false, true, 3) && model.tx_filter, "TX socket received traffic");
        const uint32_t id = 0x200;
        model.fail_option = CAN_RAW_RECV_OWN_MSGS;
        check(!tx.watch_transmit(&id, 1, error), "TX echo configuration failure ignored");
        model.fail_option = CAN_RAW_FILTER;
        check(!tx.open("test", error, true, true, 3), "TX receive filter failure ignored");
    }
    model = {};
    {
        direct::SocketCan can;
        direct::CanFrame frame;
        check(can.receive(frame, 0, error) == -1 && !can.send(frame, error) && !model.sends,
              "closed CAN must not appear healthy");
        check(!can.open("", error) && !can.open(std::string(IFNAMSIZ, 'x'), error) && !model.sockets,
              "invalid interface must not open socket");
    }
    model = {};
    {
        direct::SocketCan can;
        model.mtu = CAN_MTU;
        check(!can.open("test", error, true) && model.closes == 1, "FD must not silently degrade to classic");
    }
    model = {};
    {
        direct::SocketCan can;
        model.fail_option = CAN_RAW_FD_FRAMES;
        check(!can.open("test", error, true) && model.closes == 1, "FD sockopt failure leaked fd");
    }
    model = {};
    {
        direct::SocketCan can;
        model.fail_bind = true;
        check(!can.open("test", error) && model.closes == 1, "bind failure leaked socket");
    }
    model = {};
    {
        direct::SocketCan can;
        model.fail_option = SO_TIMESTAMPNS;
        check(can.open("test", error) && !can.stats().kernel_timestamp_enabled,
              "optional diagnostics must not create new control gate");
        check((model.socket_type & SOCK_NONBLOCK) && (model.socket_type & SOCK_CLOEXEC),
              "CAN socket flags missing");
        can.close();
        can.close();
        check(model.closes == 1, "CAN close must be idempotent");
    }
}

void can_cases() {
    model = {};
    std::string error;
    direct::SocketCan can;
    check(can.open("test", error, true), "FD socket failed");
    direct::CanFrame tx;
    tx.id = 0x123;
    tx.length = 8;
    tx.data[7] = 0xab;
    check(can.send(tx, error) && model.last_sent.size() == CAN_MTU, "classic output changed format");
    tx.can_fd = true;
    tx.brs = true;
    check(can.send(tx, error) && model.last_sent.size() == CANFD_MTU, "8-byte FD must stay an FD datagram");
    canfd_frame written{};
    std::memcpy(&written, model.last_sent.data(), sizeof written);
    check(written.len == 8 && (written.flags & CANFD_BRS) && written.data[7] == 0xab, "FD BRS/payload lost");
    tx.length = 64;
    tx.data[63] = 0xee;
    check(can.send(tx, error), "64-byte FD send rejected");
    const auto before = model.sends;
    tx.length = 65;
    check(!can.send(tx, error) && model.sends == before, "oversize payload reached OS");
    tx.length = 8;
    tx.remote = true;
    check(!can.send(tx, error) && model.sends == before, "FD remote frame reached OS");
    tx.remote = false;
    model.send_error = EAGAIN;
    check(!can.send(tx, error) && model.sends == before + 1, "failed send was automatically retried");
    model.send_error = 0;
    model.forced_send = 3;
    check(!can.send(tx, error) && model.sends == before + 2, "partial datagram was retried as a byte stream");
    model.forced_send = -1;
    canfd_frame rx{};
    rx.can_id = 0x123;
    rx.len = 64;
    rx.flags = CANFD_BRS | CANFD_ESI;
    rx.data[63] = 0x99;
    packet(rx);
    model.timestamp = model.drops = true;
    model.message_flags = MSG_DONTROUTE | MSG_CONFIRM;
    direct::CanFrame result;
    check(can.receive(result, 0, error) == 1 && result.can_fd && result.brs && result.error_state_indicator &&
              result.data[63] == 0x99,
          "FD receive lost format or bytes");
    check(result.local_echo && result.own_confirmation && result.host_monotonic_ns > 0,
          "local completion must retain origin metadata");
    check(result.kernel_timestamp_valid && result.kernel_realtime_ns == 1000000030 &&
              result.drop_counter_valid && result.socket_drop_count == 9,
          "kernel diagnostics missing or clock domains mixed");
    can_frame classic{};
    classic.can_id = 0x201;
    classic.can_dlc = 8;
    classic.data[7] = 7;
    packet(classic);
    model.message_flags = 0;
    check(can.receive(result, 0, error) == 1 && !result.can_fd && !result.brs && result.data[7] == 7,
          "FD-enabled reader must still accept classic frames");
    classic.can_id = CAN_ERR_FLAG | 0x80;
    packet(classic);
    check(can.receive(result, 0, error) == 1 && result.error && can.stats().error_frames == 1,
          "error frame must remain distinguishable");
    result.id = 0x55;
    model.read_error = EAGAIN;
    check(can.receive(result, 0, error) == 0 && result.id == 0x55 && can.observed_empty(),
          "empty read published stale frame or missed queue boundary");
    model.read_error = EINTR;
    check(can.receive(result, 0, error) == 0 && !can.observed_empty(), "interrupted recvmsg released queue");
    model.read_error = 0;
    model.poll_error = EINTR;
    check(can.receive(result, 0, error) == 0 && !can.observed_empty(), "interrupted poll released queue");
    model.poll_error = 0;
    model.poll_result = 0;
    check(can.receive(result, 0, error) == 0 && can.observed_empty(), "empty poll missed queue boundary");
    model.poll_result = 1;
    model.message_flags = MSG_TRUNC;
    check(can.receive(result, 0, error) == -1 && result.id == 0x55, "truncated frame published");
    model.message_flags = 0;
    model.packet.resize(7);
    check(can.receive(result, 0, error) == -1, "short datagram accepted");
    rx.len = 65;
    packet(rx);
    check(can.receive(result, 0, error) == -1, "invalid FD length accepted");
    model.events = POLLHUP;
    check(can.receive(result, 0, error) == -1, "link loss accepted");
    const auto generation = can.stats().generation;
    can.close();
    model.events = POLLIN;
    check(can.open("test", error) && can.stats().generation == generation + 1,
          "new socket must have a new generation");
    tx.length = 8;
    check(!can.send(tx, error), "FD send allowed through classic-only open");
}
}

int main() {
    try {
        serial_cases();
        open_cases();
        can_cases();
        std::cout
            << "PASS actual POSIX transport sources with syscall stand-ins: framing, cleanup, errors, timestamps, drops and no TX retries\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
}
