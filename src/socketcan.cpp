#include "socketcan.hpp"
#include <algorithm>
#include <cerrno>
#include <cstring>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace direct {
SocketCan::~SocketCan() { close(); }
void SocketCan::close() { if (fd_ >= 0) { ::close(fd_); fd_ = -1; } }
bool SocketCan::open(const std::string& interface, std::string& error) {
    close();
    auto index = if_nametoindex(interface.c_str());
    if (index == 0) { error = std::strerror(errno); return false; }
    fd_ = socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
    if (fd_ < 0) { error = std::strerror(errno); return false; }
    can_err_mask_t mask = CAN_ERR_MASK;
    if (setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &mask, sizeof mask) < 0) { error = std::strerror(errno); close(); return false; }
    sockaddr_can address{}; address.can_family = AF_CAN; address.can_ifindex = static_cast<int>(index);
    if (bind(fd_, reinterpret_cast<sockaddr*>(&address), sizeof address) < 0) { error = std::strerror(errno); close(); return false; }
    return true;
}
int SocketCan::receive(CanFrame& frame, int timeout_ms, std::string& error) {
    pollfd p{fd_, POLLIN, 0}; int result = poll(&p, 1, timeout_ms);
    if (result < 0) { if (errno == EINTR) return 0; error = std::strerror(errno); return -1; }
    if (result == 0) return 0;
    if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) { error = "CAN interface unavailable"; return -1; }
    if (!(p.revents & POLLIN)) return 0;
    can_frame raw{}; auto n = ::read(fd_, &raw, sizeof raw);
    if (n != sizeof raw) { error = n < 0 ? std::strerror(errno) : "incomplete CAN frame"; return -1; }
    frame = {}; frame.extended = raw.can_id & CAN_EFF_FLAG; frame.remote = raw.can_id & CAN_RTR_FLAG; frame.error = raw.can_id & CAN_ERR_FLAG;
    frame.id = raw.can_id & (frame.extended || frame.error ? CAN_EFF_MASK : CAN_SFF_MASK);
    frame.length = raw.can_dlc > 8 ? 8 : raw.can_dlc;
    std::copy(raw.data, raw.data + frame.length, frame.data.begin());
    return 1;
}
bool SocketCan::send(const CanFrame& frame, std::string& error) {
    if (fd_ < 0) { error = "CAN interface is not open"; return false; }
    if (frame.error || frame.length > 8 || frame.id > (frame.extended ? CAN_EFF_MASK : CAN_SFF_MASK)) {
        error = "invalid CAN frame"; return false;
    }
    can_frame raw{};
    raw.can_id = frame.id | (frame.extended ? CAN_EFF_FLAG : 0u) | (frame.remote ? CAN_RTR_FLAG : 0u);
    raw.can_dlc = frame.length;
    if (!frame.remote) std::copy(frame.data.begin(), frame.data.begin() + frame.length, raw.data);
    auto written = ::send(fd_, &raw, sizeof raw, MSG_DONTWAIT);
    if (written != static_cast<ssize_t>(sizeof raw)) { error = written < 0 ? std::strerror(errno) : "incomplete CAN send"; return false; }
    return true;
}
}
