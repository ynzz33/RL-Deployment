// 按序列号定位并核对双路转换器的 USB 地址。
#include "usb_identity.hpp"
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace direct::control {
namespace {
std::string text_file(const std::filesystem::path& path) {
    std::ifstream file(path);
    std::string value;
    std::getline(file, value);
    return value;
}
}

std::string dual_can_usb_address(const std::string& serial) {
    std::string result;
    for (const auto& entry : std::filesystem::directory_iterator("/sys/bus/usb/devices")) {
        const auto& path = entry.path();
        if (text_file(path / "idVendor") != "34b7" || text_file(path / "idProduct") != "6632" ||
            text_file(path / "serial") != serial)
            continue;
        const auto bus = text_file(path / "busnum"), device = text_file(path / "devnum");
        if (bus.empty() || device.empty() || !result.empty())
            throw std::runtime_error("Invalid or duplicate dual CAN USB identity: " + serial);
        result = bus + ":" + device;
    }
    if (result.empty())
        throw std::runtime_error("Dual CAN USB serial unavailable: " + serial);
    return result;
}
}
