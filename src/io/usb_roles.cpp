#include "usb_roles.hpp"
#ifdef DIRECT_NATIVE_SOCKETCAN
#include "can/socketcan_identity.hpp"
#include "imu_adapter.hpp"
#endif
#include <fstream>
#include <stdexcept>
#ifdef __linux__
#include <sys/stat.h>
#endif

namespace direct::control {
namespace {
namespace fs = std::filesystem;

std::string field(const fs::path& file) {
    std::ifstream stream(file);
    std::string value;
    std::getline(stream, value);
    return value;
}

void select(UsbRole& role, const fs::path& sys, const char* name) {
    if (!role.sys.empty())
        throw std::runtime_error(std::string("Ambiguous USB role: ") + name);
    role.sys = sys;
}

void resolve_tty(UsbRole& role, const fs::path& dev, const char* name, bool can = false) {
    if (role.sys.empty())
        throw std::runtime_error(std::string("Missing USB role: ") + name);
    const auto bus = field(role.sys / "busnum");
    const auto number = field(role.sys / "devnum");
    if (bus.empty() || number.empty())
        throw std::runtime_error("USB device is enumerating: " + role.sys.string());
    role.address = bus + ":" + number;
    // CH341 和 CP210x 的 ttyUSB 在接口目录内，达妙的 CDC ACM 在接口的 tty 子目录内。
#if defined(_WIN32) && defined(DIRECT_USB_ROLE_HOST_TEST)
    auto interface = role.sys / "interface0"; // Windows 测试目录名不能含冒号。
#else
    auto interface = role.sys / (role.sys.filename().string() + (can ? ":1.3" : ":1.0"));
#endif
    if (can)
        interface /= "tty";
    for (const auto& entry : fs::directory_iterator(interface)) {
        const auto node = entry.path().filename();
        if (node.string().rfind(can ? "ttyACM" : "ttyUSB", 0) != 0)
            continue;
        if (!role.tty.empty())
            throw std::runtime_error(std::string("Ambiguous tty for ") + name);
        role.tty = (dev / node).string();
    }
#if defined(_WIN32) && defined(DIRECT_USB_ROLE_HOST_TEST)
    if (role.tty.empty() || !fs::is_regular_file(role.tty))
#else
    if (role.tty.empty() || !fs::is_character_file(role.tty))
#endif
        throw std::runtime_error(std::string("No usable tty for ") + name);
}
}

bool same_serial_device(const std::string& first, const std::string& second) {
#ifdef __linux__
    struct stat a{}, b{};
    if (::stat(first.c_str(), &a) != 0 || ::stat(second.c_str(), &b) != 0)
        throw std::runtime_error("Cannot resolve both serial device paths");
    if (S_ISCHR(a.st_mode) && S_ISCHR(b.st_mode))
        return a.st_rdev == b.st_rdev;
    return a.st_dev == b.st_dev && a.st_ino == b.st_ino;
#else
    return fs::equivalent(first, second);
#endif
}

namespace {
UsbRoles scan_roles(const std::string& serial, const fs::path& sys, [[maybe_unused]] const fs::path& dev,
                    UsbRole UsbRoles::*only) {
    if (serial.empty())
        throw std::invalid_argument("CAN serial is required for USB discovery");
    UsbRoles roles;
#ifdef DIRECT_NATIVE_SOCKETCAN
    roles.can = discover_can_pair(serial, sys).adapter;
#else
    for (const auto& entry : fs::directory_iterator(sys)) {
        const auto& path = entry.path();
        if (path.filename().string().find(':') == std::string::npos &&
            field(path / "idVendor") == "34b7" && field(path / "idProduct") == "6632" &&
            field(path / "serial") == serial)
            select(roles.can, path, "CAN");
    }
    resolve_tty(roles.can, dev, "CAN", true);
#endif
    const auto port = roles.can.sys.filename().string();
    const auto dot = port.rfind('.');
    if (dot == std::string::npos)
        throw std::runtime_error("CAN must share the external hub with IMU and RC");
    const auto hub_name = port.substr(0, dot);
    roles.hub = sys / hub_name;
    roles.dedicated_hub = field(roles.hub / "idVendor") == "05e3" &&
                          field(roles.hub / "idProduct") == "0608" && field(roles.hub / "maxchild") == "4";
    for (const auto& entry : fs::directory_iterator(sys)) {
        const auto& path = entry.path();
        const auto node = path.filename().string();
        if (node.find(':') != std::string::npos || node.rfind(hub_name + ".", 0) != 0 ||
            path == roles.can.sys)
            continue;
#ifdef DIRECT_NATIVE_SOCKETCAN
        // 只认实测的 HI229 转换器，避免同型号的其他串口被误认，换口后仍按序列号识别。
        if (node.rfind('.') == hub_name.size() && is_imu_cp2102n(path)) {
            if (!only || only == &UsbRoles::imu)
                select(roles.imu, path, "IMU");
            continue;
        }
#endif
        if (node.rfind('.') == hub_name.size() && field(path / "idVendor") == "1a86" &&
            field(path / "idProduct") == "7523") {
            const auto revision = field(path / "bcdDevice");
            if (revision == "8134") {
                if (!only || only == &UsbRoles::remote)
                    select(roles.remote, path, "RC");
                continue;
            }
            if (revision == "0264") {
                if (!only || only == &UsbRoles::imu)
                    select(roles.imu, path, "IMU");
                continue;
            }
        }
        roles.dedicated_hub = false;
    }
    return roles;
}
}

UsbRole discover_serial_role(const std::string& serial, const std::string& can_address,
                             UsbRole UsbRoles::*role, const fs::path& sys, const fs::path& dev) {
    if (role != &UsbRoles::imu && role != &UsbRoles::remote)
        throw std::invalid_argument("Expected IMU or RC");
    auto roles = scan_roles(serial, sys, dev, role);
    if (can_address.empty() || roles.can.address != can_address)
        throw std::runtime_error("CAN address changed during serial discovery");
    auto& selected = roles.*role;
    resolve_tty(selected, dev, role == &UsbRoles::imu ? "IMU" : "RC");
    return selected;
}

UsbRoles discover_usb_roles(const std::string& serial, const fs::path& sys, const fs::path& dev) {
    auto roles = scan_roles(serial, sys, dev, nullptr);
    resolve_tty(roles.remote, dev, "RC");
    resolve_tty(roles.imu, dev, "IMU");
    if (same_serial_device(roles.imu.tty, roles.remote.tty))
        throw std::runtime_error("IMU and RC resolve to the same tty");
    return roles;
}
}
