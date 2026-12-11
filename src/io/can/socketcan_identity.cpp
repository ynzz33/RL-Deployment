#include "socketcan_identity.hpp"
#include "usb_identity.hpp"
#include <charconv>
#include <fstream>
#include <stdexcept>

namespace direct::control {
namespace {
namespace fs = std::filesystem;

std::string read_field(const fs::path& path) {
    std::string value;
    std::ifstream file(path);
    std::getline(file, value);
    return value;
}

unsigned number(const fs::path& path) {
    auto value = read_field(path);
    const bool hex = value.rfind("0x", 0) == 0;
    const auto end = value.data() + value.size();
    unsigned n = 0;
    const auto parsed = std::from_chars(value.data() + (hex ? 2 : 0), end, n, hex ? 16 : 10);
    if (parsed.ec != std::errc{} || parsed.ptr != end)
        throw std::runtime_error("Invalid network identity: " + path.string());
    return n;
}
}

CanPair discover_can_pair(const std::string& serial, const fs::path& sys) {
    if (serial.empty())
        throw std::invalid_argument("gs_usb serial required");
    CanPair pair;
    for (const auto& entry : fs::directory_iterator(sys)) {
        const auto path = entry.path();
        if (path.filename().string().find(':') != std::string::npos || read_field(path / "serial") != serial)
            continue;
        if (!pair.adapter.sys.empty())
            throw std::runtime_error("Duplicate CAN USB serial");
        pair.adapter.sys = path;
        const auto bus = number(path / "busnum");
        const auto device = number(path / "devnum");
        if (!bus || !device)
            throw std::runtime_error("Incomplete gs_usb enumeration");
        pair.adapter.address = std::to_string(bus) + ":" + std::to_string(device);
        // 只在精确匹配的 USB 父设备下找驱动接口。排除板载 CAN、vcan 和其他适配器。
        for (const auto& child : fs::directory_iterator(path)) {
            const auto iface = child.path();
            if (!fs::is_regular_file(iface / "bInterfaceNumber") || !fs::is_directory(iface / "net"))
                continue;
            std::ifstream uevent(iface / "uevent");
            std::string line;
            bool gs_usb = false;
            while (std::getline(uevent, line))
                if (line == "DRIVER=gs_usb")
                    gs_usb = true;
            if (!gs_usb)
                throw std::runtime_error("Unexpected CAN USB driver");
            for (const auto& net : fs::directory_iterator(iface / "net")) {
                const auto id = number(net.path() / "dev_id");
                const auto index = number(net.path() / "ifindex");
                const auto name = net.path().filename().string();
                if (id >= pair.ports.size() || pair.ports[id].index || !index || index > 0x7fffffffU ||
                    number(net.path() / "type") != 280 || name.empty() || name.size() >= 16)
                    throw std::runtime_error("Invalid or ambiguous gs_usb channel");
                pair.ports[id] = {name, index};
            }
        }
    }
    if (!pair.ports[0].index || !pair.ports[1].index || pair.ports[0].name == pair.ports[1].name ||
        pair.ports[0].index == pair.ports[1].index)
        throw std::runtime_error("Expected two gs_usb CAN ports on the specified USB serial");
    return pair;
}

std::string dual_can_usb_address(const std::string& serial) {
    return discover_can_pair(serial).adapter.address;
}
}
