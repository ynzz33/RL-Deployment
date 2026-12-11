#pragma once

#include <filesystem>
#include <string>

namespace direct::control {
struct UsbRole {
    std::filesystem::path sys;
    std::string tty;
    std::string address;
};

struct UsbRoles {
    std::filesystem::path hub;
    UsbRole remote, imu, can;
    bool dedicated_hub = false;
};

// Linux 串口按设备号匹配，允许使用指向同一设备的不同路径。
bool same_serial_device(const std::string& first, const std::string& second);

// 由指定 CAN 的序列号找到同一集线器下的两个串口，缺失或不唯一时拒绝绑定。
UsbRoles discover_usb_roles(const std::string& serial,
                            const std::filesystem::path& sys = "/sys/bus/usb/devices",
                            const std::filesystem::path& dev = "/dev");
}
