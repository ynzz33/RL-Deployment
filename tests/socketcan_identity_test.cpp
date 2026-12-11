#include "io/can/socketcan_link.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;
using namespace direct::control;

namespace {
void check(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}

void port(const fs::path& dir, unsigned id, unsigned index) {
    fs::create_directories(dir);
    std::ofstream(dir / "dev_id") << "0x" << id;
    std::ofstream(dir / "ifindex") << index;
    std::ofstream(dir / "type") << "280";
}

void run(const fs::path& root) {
    auto dev = root / "1-2.1.2";
    auto iface = dev / "interface0";
    auto net = iface / "net";
    fs::create_directories(net);
    std::ofstream(iface / "bInterfaceNumber") << "00";
    std::ofstream(dev / "busnum") << 1;
    std::ofstream(dev / "devnum") << 17;
    std::ofstream(dev / "serial") << "BOUND";
    std::ofstream(iface / "uevent") << "DRIVER=gs_usb\n";
    auto discover = [&] { return discover_can_pair("BOUND", root); };
    auto rejects = [&] {
        try { discover(); } catch (const std::runtime_error&) { return true; }
        return false;
    };
    port(net / "can3", 1, 31);
    check(rejects(), "missing second port");
    port(net / "can7", 0, 32);
    auto pair = discover();
    check(pair.ports[0].name == "can7" && pair.ports[1].name == "can3" &&
              pair.adapter.address == "1:17" && pair.matches(discover()), "unstable port order");
    port(net / "can3", 0, 31);
    check(rejects(), "duplicate dev_id");
    port(net / "can3", 1, 32);
    check(rejects(), "duplicate ifindex");
    port(net / "can3", 1, 33);
    check(!pair.matches(discover()), "ifindex replacement");
    std::ofstream(iface / "uevent") << "DRIVER=mttcan\n";
    check(rejects(), "non gs_usb link");
    std::ofstream(iface / "uevent") << "DRIVER=gs_usb\n";
    port(net / "can3", 1, 31);
    std::ofstream(dev / "devnum") << 18;
    check(!pair.matches(discover()), "USB re-enumeration");
    fs::create_directory(root / "other");
    std::ofstream(root / "other" / "serial") << "BOUND";
    check(rejects(), "ambiguous USB ownership");
    CanLink hip{true, true, false, 72, 1000000, 4000000, 750, 700};
    CanLink wheel{true, false, false, 16, 1000000, 0, 750, 0};
    check(hip.matches(true) && wheel.matches(false) && !hip.matches(false) && !wheel.matches(true),
          "mixed CAN roles");
    hip.data_sample_point = 750;
    check(!hip.matches(true), "unexpected FD sample point");
    hip.data_sample_point = 700;
    hip.data_bitrate = 5000000;
    wheel.up = false;
    check(!hip.matches(true) && !wheel.matches(false), "wrong bitrate or down link");
}
}

int main() {
    const auto dir = fs::temp_directory_path() /
        ("direct-native-identity-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    if (!fs::create_directory(dir))
        return 1;
    try {
        run(dir);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        fs::remove_all(dir);
        return 1;
    }
    fs::remove_all(dir);
}
