#include "socketcan_link.hpp"
#include <array>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <linux/can/netlink.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <spawn.h>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/wait.h>
#include <system_error>
#include <unistd.h>
#include <vector>

namespace direct::control {
namespace {
struct RouteSocket {
    int fd = ::socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, NETLINK_ROUTE);
    ~RouteSocket() {
        if (fd >= 0)
            ::close(fd);
    }
};

const rtattr* find_attr(const void* data, int length, unsigned type) {
    for (auto* a = static_cast<const rtattr*>(data); RTA_OK(a, length); a = RTA_NEXT(a, length))
        if ((a->rta_type & NLA_TYPE_MASK) == type)
            return a;
    return nullptr;
}

const rtattr* child(const rtattr* parent, unsigned type) {
    return parent ? find_attr(RTA_DATA(parent), int(RTA_PAYLOAD(parent)), type) : nullptr;
}

template <typename T> T value(const rtattr* a) {
    if (!a || RTA_PAYLOAD(a) < sizeof(T))
        throw std::runtime_error("Missing CAN link attribute");
    T result{};
    std::memcpy(&result, RTA_DATA(a), sizeof(T));
    return result;
}

template <typename Stats> bool decode_rx(const rtattr* attr, CanRxSnapshot& rx) noexcept {
    Stats stats{};
    // 内核版本可能只在尾部增加字段，只读取所需前缀，避免未对齐访问。
    constexpr auto bytes = offsetof(Stats, rx_dropped) + sizeof(stats.rx_dropped);
    if (!attr || RTA_PAYLOAD(attr) < bytes)
        return false;
    std::memcpy(&stats, RTA_DATA(attr), bytes);
    rx.packets = stats.rx_packets;
    rx.dropped = stats.rx_dropped;
    rx.errors = stats.rx_errors;
    rx.bits = sizeof(stats.rx_dropped) * 8;
    return true;
}

void check_index(const CanPort& port) {
    if (!port.index || if_nametoindex(port.name.c_str()) != port.index)
        throw std::runtime_error("CAN interface changed: " + port.name);
}

// 仅启动或后台监测线程调用。设备名作为独立参数，不经过 shell。
void run_ip(const CanPort& port, std::vector<std::string> args) {
    check_index(port);
    std::vector<char*> argv;
    for (auto& arg : args)
        argv.push_back(arg.data());
    argv.push_back(nullptr);
    const char* path = ::access("/usr/sbin/ip", X_OK) == 0 ? "/usr/sbin/ip" : "/sbin/ip";
    pid_t pid{};
    const int error = ::posix_spawn(&pid, path, nullptr, nullptr, argv.data(), environ);
    if (error)
        throw std::system_error(error, std::generic_category(), path);
    int status = 0;
    pid_t waited;
    do {
        waited = ::waitpid(pid, &status, 0);
    } while (waited < 0 && errno == EINTR);
    if (waited != pid || !WIFEXITED(status) || WEXITSTATUS(status))
        throw std::runtime_error("Cannot configure or bring up " + port.name);
}

void configure_down_port(const CanPort& port, bool hips) {
    std::vector<std::string> args{"ip", "link", "set", "dev", port.name, "type", "can",
                                  "bitrate", "1000000", "sample-point", "0.750"};
    if (hips)
        args.insert(args.end(), {"dbitrate", "4000000", "dsample-point", "0.700"});
    args.insert(args.end(), {"fd", hips ? "on" : "off"});
    run_ip(port, args);
    run_ip(port, {"ip", "link", "set", "dev", port.name, "up"});
}
}

CanLinkEvents::~CanLinkEvents() {
    close();
}

void CanLinkEvents::open() {
    close();
    fd_ = ::socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, NETLINK_ROUTE);
    sockaddr_nl address{};
    address.nl_family = AF_NETLINK;
    address.nl_groups = RTMGRP_LINK;
    if (fd_ < 0 || ::bind(fd_, reinterpret_cast<sockaddr*>(&address), sizeof address) < 0)
        throw std::system_error(errno, std::generic_category(), "Subscribe CAN link changes");
}

void CanLinkEvents::close() noexcept {
    if (fd_ >= 0)
        ::close(fd_);
    fd_ = -1;
}

LinkEvent CanLinkEvents::read(const CanPair& pair) noexcept {
    LinkEvent event = LinkEvent::None;
    alignas(nlmsghdr) unsigned char buffer[16384];
    for (unsigned i = 0; i < 8; ++i) {
        sockaddr_nl sender{};
        socklen_t length = sizeof sender;
        const auto count = ::recvfrom(fd_, buffer, sizeof buffer, MSG_TRUNC | MSG_DONTWAIT,
                                      reinterpret_cast<sockaddr*>(&sender), &length);
        if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
            break;
        if (count <= 0 || count > ssize_t(sizeof buffer) || sender.nl_pid)
            return LinkEvent::Interrupted;
        unsigned remaining = unsigned(count);
        for (auto* h = reinterpret_cast<nlmsghdr*>(buffer); NLMSG_OK(h, remaining);
             h = NLMSG_NEXT(h, remaining)) {
            if (NLMSG_ALIGN(h->nlmsg_len) > remaining || h->nlmsg_type == NLMSG_OVERRUN ||
                h->nlmsg_type == NLMSG_ERROR)
                return LinkEvent::Interrupted;
            if (h->nlmsg_type != RTM_NEWLINK && h->nlmsg_type != RTM_DELLINK)
                continue;
            if (h->nlmsg_len < NLMSG_LENGTH(sizeof(ifinfomsg)))
                return LinkEvent::Interrupted;
            const auto* info = static_cast<const ifinfomsg*>(NLMSG_DATA(h));
            if (info->ifi_index != int(pair.ports[0].index) && info->ifi_index != int(pair.ports[1].index))
                continue;
            if (h->nlmsg_type == RTM_DELLINK)
                return LinkEvent::Removed;
            if (!(info->ifi_flags & IFF_UP))
                event = LinkEvent::Interrupted;
            else if (event == LinkEvent::None)
                event = LinkEvent::Changed;
        }
        if (remaining)
            return LinkEvent::Interrupted;
    }
    return event;
}

CanLink inspect_can_link(const CanPort& port, CanRxSnapshot* rx) {
    check_index(port);
    RouteSocket route;
    struct Request {
        nlmsghdr header;
        ifinfomsg info;
    } request{};
    request.header.nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
    request.header.nlmsg_type = RTM_GETLINK;
    request.header.nlmsg_flags = NLM_F_REQUEST;
    request.header.nlmsg_seq = 1;
    request.info.ifi_index = int(port.index);
    sockaddr_nl kernel{};
    kernel.nl_family = AF_NETLINK;
    if (route.fd < 0 || ::sendto(route.fd, &request, request.header.nlmsg_len, 0,
                                 reinterpret_cast<sockaddr*>(&kernel), sizeof kernel) < 0)
        throw std::system_error(errno, std::generic_category(), "RTM_GETLINK " + port.name);
    // RTM_GETLINK 的 sendto 可能阻塞，只允许在启动或后台复核路径使用。
    alignas(nlmsghdr) std::array<unsigned char, 16384> data{};
    sockaddr_nl sender{};
    socklen_t size = sizeof sender;
    const auto count = ::recvfrom(route.fd, data.data(), data.size(), MSG_TRUNC,
                                  reinterpret_cast<sockaddr*>(&sender), &size);
    if (rx) {
        *rx = {};
        rx->sampled_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    auto* hdr = reinterpret_cast<nlmsghdr*>(data.data());
    if (count < int(NLMSG_LENGTH(sizeof(ifinfomsg))) || count > int(data.size()) || sender.nl_pid ||
        !NLMSG_OK(hdr, count) || hdr->nlmsg_len < NLMSG_LENGTH(sizeof(ifinfomsg)) ||
        hdr->nlmsg_seq != 1 || hdr->nlmsg_type != RTM_NEWLINK)
        throw std::runtime_error("Invalid RTM_GETLINK result: " + port.name);
    auto* info = static_cast<ifinfomsg*>(NLMSG_DATA(hdr));
    if (info->ifi_index != int(port.index))
        throw std::runtime_error("CAN ifindex changed");
    const auto attr = [&](unsigned type) {
        return find_attr(IFLA_RTA(info), int(IFLA_PAYLOAD(hdr)), type);
    };
    const auto* link = attr(IFLA_LINKINFO);
    const auto* kind = child(link, IFLA_INFO_KIND);
    if (!kind || RTA_PAYLOAD(kind) != 4 || std::memcmp(RTA_DATA(kind), "can", 4))
        throw std::runtime_error("Not a physical CAN link: " + port.name);
    CanLink result;
    result.up = (info->ifi_flags & IFF_UP) != 0;
    result.mtu = value<uint32_t>(attr(IFLA_MTU));
    if (!result.up)
        return result;
    if (rx && !decode_rx<rtnl_link_stats64>(attr(IFLA_STATS64), *rx))
        decode_rx<rtnl_link_stats>(attr(IFLA_STATS), *rx);
    const auto* can = child(link, IFLA_INFO_DATA);
    const auto mode = value<can_ctrlmode>(child(can, IFLA_CAN_CTRLMODE)).flags;
    const auto state = value<uint32_t>(child(can, IFLA_CAN_STATE));
    result.bus_off = state == CAN_STATE_BUS_OFF &&
                     !(mode & (CAN_CTRLMODE_LISTENONLY | CAN_CTRLMODE_LOOPBACK | CAN_CTRLMODE_FD_NON_ISO));
    result.fd = (mode & CAN_CTRLMODE_FD) != 0;
    result.unusable = state >= CAN_STATE_BUS_OFF ||
                      (mode & (CAN_CTRLMODE_LISTENONLY | CAN_CTRLMODE_LOOPBACK | CAN_CTRLMODE_FD_NON_ISO));
    const auto nominal = value<can_bittiming>(child(can, IFLA_CAN_BITTIMING));
    result.bitrate = nominal.bitrate;
    result.sample_point = nominal.sample_point;
    if (result.fd) {
        const auto data_timing = value<can_bittiming>(child(can, IFLA_CAN_DATA_BITTIMING));
        result.data_bitrate = data_timing.bitrate;
        result.data_sample_point = data_timing.sample_point;
    }
    return result;
}

bool restart_bus_off(const CanPort& port, bool hips) {
    auto link = inspect_can_link(port);
    if (!link.bus_off)
        return false;
    link.unusable = false;
    if (!link.matches(hips))
        return false;
    run_ip(port, {"ip", "link", "set", "dev", port.name, "type", "can", "restart"});
    return true;
}

std::array<CanRxSnapshot, 2> prepare_can_links(const CanPair& pair, unsigned hip_id, bool configure) {
    if (hip_id > 1)
        throw std::invalid_argument("Explicit hip dev_id 0 or 1 required");
    std::array<bool, 2> down{};
    std::array<CanRxSnapshot, 2> snapshots{};
    for (unsigned id = 0; id < 2; ++id) {
        const auto state = inspect_can_link(pair.ports[id]);
        down[id] = !state.up;
        if (!state.matches(id == hip_id) && (state.up || !configure))
            throw std::runtime_error("Incorrect CAN link state, mode or bitrate: " + pair.ports[id].name);
    }
    for (unsigned id = 0; id < 2; ++id) {
        if (down[id])
            configure_down_port(pair.ports[id], id == hip_id);
        if (!inspect_can_link(pair.ports[id], &snapshots[id]).matches(id == hip_id))
            throw std::runtime_error("Cannot verify CAN link " + pair.ports[id].name);
        snapshots[id].already_up = !down[id];
    }
    return snapshots;
}

void quiesce_can_links(const CanPair& pair) {
    for (const auto& port : pair.ports) {
        if (inspect_can_link(port).up)
            run_ip(port, {"ip", "link", "set", "dev", port.name, "down"});
    }
    for (const auto& port : pair.ports)
        if (inspect_can_link(port).up)
            throw std::runtime_error("Cannot quiesce CAN link " + port.name);
}
}
