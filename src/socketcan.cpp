// CAN 接口打开、单帧收发及时间戳/丢帧诊断。
#include "socketcan.hpp"
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace direct {
namespace {
void failure(std::string& error, const char* operation, int code) {
    error = std::string(operation) + ": " + std::strerror(code);
}

bool transient(int code) {
    return code == EAGAIN || code == EWOULDBLOCK || code == EINTR;
}
}

SocketCan::~SocketCan() {
    close();
}

void SocketCan::close() {
    if (fd_ >= 0)
        ::close(fd_);
    fd_ = -1;
    fd_enabled_ = false;
    stats_.kernel_timestamp_enabled = false;
    stats_.drop_counter_enabled = false;
}

bool SocketCan::open(const std::string& interface, std::string& error, bool enable_fd,
                     bool transmit_only, unsigned expected_index) {
    // 1. 释放旧接口，检查名称并创建非阻塞套接字。
    close();
    error.clear();
    if (interface.empty() || interface.size() >= IFNAMSIZ) {
        failure(error, "CAN interface name", EINVAL);
        return false;
    }
    const auto index = if_nametoindex(interface.c_str());
    if (!index) {
        failure(error, "if_nametoindex", errno);
        return false;
    }
    if (expected_index && index != expected_index) {
        failure(error, "CAN interface changed before bind", ENODEV);
        return false;
    }
    fd_ = socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, CAN_RAW);
    if (fd_ < 0) {
        failure(error, "CAN socket", errno);
        return false;
    }
    const auto reject = [&](const char* operation) {
        const int code = errno;
        close();
        failure(error, operation, code);
        return false;
    };
    // 2. 按需核对 FD 能力，设置接收格式与诊断选项。
    if (enable_fd) {
        ifreq request{};
        std::copy(interface.begin(), interface.end(), request.ifr_name);
        if (ioctl(fd_, SIOCGIFMTU, &request) < 0)
            return reject("CAN interface MTU");
        if (request.ifr_mtu != CANFD_MTU) {
            errno = EOPNOTSUPP;
            return reject("CAN FD interface required");
        }
        const int enabled = 1;
        if (setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enabled, sizeof enabled) < 0)
            return reject("CAN_RAW_FD_FRAMES");
    }
    // 独立发送套接字不积压自己永远不会消费的反馈和错误帧。
    if (transmit_only && setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, nullptr, 0) < 0)
        return reject("CAN_RAW_FILTER (TX only)");
    can_err_mask_t mask = transmit_only ? 0 : CAN_ERR_MASK;
    if (setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &mask, sizeof mask) < 0)
        return reject("CAN_RAW_ERR_FILTER");
    const int enabled = 1;
    // 诊断选项可选，不产生控制许可。
    stats_.kernel_timestamp_enabled =
        setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMPNS, &enabled, sizeof enabled) == 0;
    stats_.drop_counter_enabled = setsockopt(fd_, SOL_SOCKET, SO_RXQ_OVFL, &enabled, sizeof enabled) == 0;
    // 3. 绑定已配置接口，建立新会话代次。
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = static_cast<int>(index);
    if (bind(fd_, reinterpret_cast<sockaddr*>(&address), sizeof address) < 0)
        return reject("CAN bind");
    fd_enabled_ = enable_fd;
    ++stats_.generation;
    return true;
}

bool SocketCan::watch_transmit(const uint32_t* ids, std::size_t count, std::string& error) {
    std::array<can_filter, 4> filters{};
    if (fd_ < 0 || !ids || !count || count > filters.size()) {
        error = "Invalid TX confirmation filter";
        return false;
    }
    for (std::size_t i = 0; i < count; ++i) {
        filters[i].can_id = ids[i];
        filters[i].can_mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG;
    }
    const int enable = 1;
    if (setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &enable, sizeof enable) < 0 ||
        setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(), count * sizeof(can_filter)) < 0) {
        failure(error, "SocketCAN TX confirmation", errno);
        return false;
    }
    return true;
}

int SocketCan::receive(CanFrame& frame, int timeout_ms, std::string& error) {
    observed_empty_ = false;
    // 1. 检查接口，等待可读事件。
    error.clear();
    const auto fail = [&](const char* operation, int code) {
        ++stats_.receive_errors;
        failure(error, operation, code);
        return -1;
    };
    if (fd_ < 0)
        return fail("CAN receive before open", EBADF);
    pollfd descriptor{fd_, POLLIN, 0};
    const int ready = ::poll(&descriptor, 1, timeout_ms);
    if (ready < 0) {
        const int code = errno;
        return code == EINTR ? 0 : fail("CAN poll", code);
    }
    if (!ready) {
        observed_empty_ = true;
        return 0;
    }
    if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))
        return fail("CAN interface unavailable", ENETDOWN);
    if (!(descriptor.revents & POLLIN))
        return 0;
    // 2. 接收单个报文，拒绝截断或不支持的帧格式。
    canfd_frame raw{};
    iovec vector{&raw, sizeof raw};
    alignas(cmsghdr) unsigned char ancillary[CMSG_SPACE(sizeof(timespec)) + CMSG_SPACE(sizeof(uint32_t))]{};
    msghdr message{};
    message.msg_iov = &vector;
    message.msg_iovlen = 1;
    message.msg_control = ancillary;
    message.msg_controllen = sizeof ancillary;
    const auto count = ::recvmsg(fd_, &message, MSG_DONTWAIT);
    const int receive_error = errno;
    const int64_t received = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::steady_clock::now().time_since_epoch())
                                 .count();
    if (count < 0) {
        observed_empty_ = receive_error == EAGAIN || receive_error == EWOULDBLOCK;
        return transient(receive_error) ? 0 : fail("CAN recvmsg", receive_error);
    }
    if ((message.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) || (count != CAN_MTU && count != CANFD_MTU))
        return fail("incomplete CAN datagram", EMSGSIZE);
    const bool is_fd = count == CANFD_MTU;
    if ((is_fd && !fd_enabled_) || raw.len > (is_fd ? CANFD_MAX_DLEN : CAN_MAX_DLEN) ||
        (is_fd && (raw.can_id & CAN_RTR_FLAG)))
        return fail("invalid CAN frame format", EPROTO);
    // 3. 解码载荷及附带的时间戳、回显和溢出诊断。
    CanFrame parsed{};
    parsed.extended = bool(raw.can_id & CAN_EFF_FLAG);
    parsed.remote = bool(raw.can_id & CAN_RTR_FLAG);
    parsed.error = bool(raw.can_id & CAN_ERR_FLAG);
    parsed.id = raw.can_id & ((parsed.extended || parsed.error) ? CAN_EFF_MASK : CAN_SFF_MASK);
    parsed.can_fd = is_fd;
    parsed.length = raw.len;
    parsed.host_monotonic_ns = received;
    parsed.brs = is_fd && bool(raw.flags & CANFD_BRS);
    parsed.error_state_indicator = is_fd && bool(raw.flags & CANFD_ESI);
    parsed.local_echo = bool(message.msg_flags & MSG_DONTROUTE);
    parsed.own_confirmation = bool(message.msg_flags & MSG_CONFIRM);
    if (!parsed.remote)
        std::copy_n(raw.data, parsed.length, parsed.data.begin());
    for (auto* item = CMSG_FIRSTHDR(&message); item; item = CMSG_NXTHDR(&message, item)) {
        if (item->cmsg_level != SOL_SOCKET)
            continue;
        if (item->cmsg_type == SCM_TIMESTAMPNS && item->cmsg_len >= CMSG_LEN(sizeof(timespec))) {
            timespec time{};
            std::memcpy(&time, CMSG_DATA(item), sizeof time);
            if (time.tv_sec >= 0 && time.tv_sec <= INT64_MAX / 1000000000 - 1 && time.tv_nsec >= 0 &&
                time.tv_nsec < 1000000000) {
                parsed.kernel_realtime_ns = int64_t(time.tv_sec) * 1000000000 + time.tv_nsec;
                parsed.kernel_timestamp_valid = true;
            }
        } else if (item->cmsg_type == SO_RXQ_OVFL && item->cmsg_len >= CMSG_LEN(sizeof(uint32_t))) {
            std::memcpy(&parsed.socket_drop_count, CMSG_DATA(item), sizeof(uint32_t));
            parsed.drop_counter_valid = true;
        }
    }
    ++stats_.received;
    if (parsed.error)
        ++stats_.error_frames;
    frame = parsed;
    return 1;
}

bool SocketCan::send(const CanFrame& frame, std::string& error) {
    // 1. 检查接口与帧格式。
    error.clear();
    const auto fail = [&](const char* operation, int code) {
        ++stats_.send_errors;
        failure(error, operation, code);
        return false;
    };
    if (fd_ < 0)
        return fail("CAN send before open", EBADF);
    if (frame.error || frame.length > (frame.can_fd ? CANFD_MAX_DLEN : CAN_MAX_DLEN) ||
        frame.id > (frame.extended ? CAN_EFF_MASK : CAN_SFF_MASK) ||
        (frame.can_fd && (!fd_enabled_ || frame.remote)) || (!frame.can_fd && frame.brs))
        return fail("invalid CAN transmit frame", EINVAL);
    // 2. 按经典/FD 格式打包，单次非阻塞提交，不自动重试。
    canfd_frame raw{};
    raw.can_id = frame.id | (frame.extended ? CAN_EFF_FLAG : 0u) | (frame.remote ? CAN_RTR_FLAG : 0u);
    raw.len = frame.length;
    const void* data = &raw;
    std::size_t size = CANFD_MTU;
    can_frame classic{};
    if (frame.can_fd) {
        raw.flags = (frame.brs ? CANFD_BRS : 0) | (frame.error_state_indicator ? CANFD_ESI : 0);
        std::copy_n(frame.data.begin(), frame.length, raw.data);
    } else {
        classic.can_id = raw.can_id;
        classic.can_dlc = frame.length;
        if (!frame.remote)
            std::copy_n(frame.data.begin(), frame.length, classic.data);
        data = &classic;
        size = CAN_MTU;
    }
    const auto count = ::send(fd_, data, size, MSG_DONTWAIT);
    if (count != static_cast<ssize_t>(size))
        return fail("CAN send (not retried)", count < 0 ? errno : EIO);
    ++stats_.sent;
    return true;
}
}
