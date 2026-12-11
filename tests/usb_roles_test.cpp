#include "io/usb_roles.hpp"
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;
using direct::control::discover_usb_roles;

namespace {
void check(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}

void device(const fs::path& path, const std::string& vid, const std::string& pid,
            const std::string& revision, const std::string& tty) {
    fs::create_directories(path);
    std::ofstream(path / "idVendor") << vid;
    std::ofstream(path / "idProduct") << pid;
    std::ofstream(path / "busnum") << 1;
    std::ofstream(path / "devnum") << path.filename().string().back();
    std::ofstream(path / "bcdDevice") << revision;
    if (tty.empty())
        return;
    const bool can = vid == "34b7";
    auto interface = path / (path.filename().string() + (can ? ":1.3" : ":1.0"));
    if (can) {
        std::ofstream(path / "serial") << "bound";
        interface /= "tty";
    }
    fs::create_directories(interface / tty);
}

void run(const fs::path& root) {
    const auto sys = root / "sys", dev = root / "dev";
    fs::create_directories(dev);
    fs::create_symlink("/dev/zero", dev / "ttyUSB0");
    fs::create_symlink("/dev/null", dev / "ttyUSB1");
#ifndef DIRECT_NATIVE_SOCKETCAN
    fs::create_symlink("/dev/full", dev / "ttyACM0");
#endif
    device(sys / "1-2.1", "05e3", "0608", "", "");
    std::ofstream(sys / "1-2.1" / "maxchild") << 4;
    device(sys / "1-2.1.1", "1a86", "7523", "8134", "ttyUSB1");
    device(sys / "1-2.1.2", "1a86", "7523", "0264", "ttyUSB0");
#ifdef DIRECT_NATIVE_SOCKETCAN
    auto can = sys / "1-2.1.4";
    device(can, "1d50", "606f", "0001", "");
    std::ofstream(can / "serial") << "bound";
    const auto iface = can / "1-2.1.4:1.0";
    fs::create_directories(iface);
    std::ofstream(iface / "bInterfaceNumber") << "00";
    std::ofstream(iface / "uevent") << "DRIVER=gs_usb\n";
    for (int i = 0; i < 2; ++i) {
        const auto net = iface / "net" / ("can" + std::to_string(5 - i));
        fs::create_directories(net);
        std::ofstream(net / "type") << 280;
        std::ofstream(net / "ifindex") << 8 + i;
        std::ofstream(net / "dev_id") << i;
    }
#else
    device(sys / "1-2.1.4", "34b7", "6632", "0001", "ttyACM0");
#endif
    const auto discover = [&] { return discover_usb_roles("bound", sys, dev); };
    const auto rejects = [&] {
        try { discover(); } catch (const std::runtime_error&) { return true; }
        return false;
    };
    const auto current = discover();
    check(current.dedicated_hub && current.imu.tty == dev / "ttyUSB0" && current.remote.tty == dev / "ttyUSB1",
          "current port layout");
    fs::remove_all(sys / "1-2.1.2");
    check(rejects(), "missing IMU");
    device(sys / "1-2.1.3", "1a86", "7523", "0264", "ttyUSB0");
    check(discover().imu.sys == sys / "1-2.1.3", "moved IMU");
    device(sys / "1-2.1.2", "1a86", "7523", "0264", "ttyUSB0");
    check(rejects(), "duplicate IMU");
    std::ofstream(sys / "1-2.1.2" / "bcdDevice") << "8134";
    check(rejects(), "duplicate RC");
    std::ofstream(sys / "1-2.1.2" / "bcdDevice") << "0000";
    check(!discover().dedicated_hub, "unknown device must block a grouped reset");
    std::ofstream(sys / "1-2.1.4" / "serial") << "different";
    check(rejects(), "different CAN serial");
}
}

int main() {
    char directory[] = "/tmp/direct-usb-role-test-XXXXXX";
    if (!mkdtemp(directory))
        return 1;
    try {
        run(directory);
        fs::remove_all(directory);
        return 0;
    } catch (const std::exception& e) {
        fs::remove_all(directory);
        std::cerr << e.what() << '\n';
        return 1;
    }
}
