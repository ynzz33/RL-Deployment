#pragma once
#include "io/usb_roles.hpp"
#include <array>
#include <filesystem>
#include <string>

namespace direct::control {
struct CanPort {
    std::string name;
    unsigned index = 0;
};

// 物理通道按 gs_usb dev_id 排列，与 canN 的枚举次序无关。
struct CanPair {
    UsbRole adapter;
    std::array<CanPort, 2> ports;
    bool matches(const CanPair& other) const noexcept {
        if (adapter.sys != other.adapter.sys || adapter.address != other.adapter.address)
            return false;
        for (unsigned i = 0; i < ports.size(); ++i)
            if (ports[i].name != other.ports[i].name || ports[i].index != other.ports[i].index)
                return false;
        return true;
    }
};

CanPair discover_can_pair(const std::string& serial,
                          const std::filesystem::path& sys = "/sys/bus/usb/devices");
}
