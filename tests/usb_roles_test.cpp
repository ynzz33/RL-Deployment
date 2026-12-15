#include "io/usb_roles.hpp"
#include "io/usb_discovery_wait.hpp"
#include <chrono>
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
#ifdef DIRECT_USB_ROLE_HOST_TEST
    auto interface = path / "interface0";
#else
    auto interface = path / (path.filename().string() + (can ? ":1.3" : ":1.0"));
#endif
    if (can) {
        std::ofstream(path / "serial") << "bound";
        interface /= "tty";
    }
    fs::create_directories(interface / tty);
}

void run(const fs::path& root) {
    const auto sys = root / "sys", dev = root / "dev";
    fs::create_directories(dev);
#ifdef DIRECT_USB_ROLE_HOST_TEST
    std::ofstream(dev / "ttyUSB0") << "imu";
    std::ofstream(dev / "ttyUSB1") << "rc";
#else
    fs::create_symlink("/dev/zero", dev / "ttyUSB0");
    fs::create_symlink("/dev/null", dev / "ttyUSB1");
#endif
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
    const auto iface = can / "interface0";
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
    using namespace direct::control;
    const auto single = [&](UsbRole UsbRoles::*role) {
        return discover_serial_role("bound", current.can.address, role, sys, dev);
    };
    const auto single_rejects = [&](UsbRole UsbRoles::*role) {
        try { single(role); } catch (const std::runtime_error&) { return true; }
        return false;
    };
    check(current.dedicated_hub && current.imu.tty == dev / "ttyUSB0" && current.remote.tty == dev / "ttyUSB1",
          "current port layout");
    fs::remove_all(sys / "1-2.1.2");
    check(rejects(), "missing IMU");
    check(single(&UsbRoles::remote).tty == dev / "ttyUSB1" && single_rejects(&UsbRoles::imu),
          "absent IMU blocked RC reopen");
#ifdef DIRECT_NATIVE_SOCKETCAN
    const auto cp = sys / "1-2.1.2";
    device(cp, "10c4", "ea60", "0100", "ttyUSB0");
    std::ofstream(cp / "serial") << "other";
    check(rejects() && single_rejects(&UsbRoles::imu), "unknown CP210x selected");
    std::ofstream(cp / "serial") << "1e2f3af252cdf011921e81c5e9520995";
    const auto bound = discover();
    check(bound.dedicated_hub && bound.imu.tty == dev / "ttyUSB0" &&
              bound.remote.tty == dev / "ttyUSB1" && single(&UsbRoles::imu).sys == cp,
          "CP2102N startup and reconnect");
    device(sys / "1-2.1.3", "1a86", "7523", "0264", "ttyUSB0");
    check(rejects() && single_rejects(&UsbRoles::imu), "two IMU candidates selected");
    fs::remove_all(sys / "1-2.1.3");
    fs::remove_all(cp);
#endif
    device(sys / "1-2.1.3", "1a86", "7523", "0264", "ttyUSB0");
    check(discover().imu.sys == sys / "1-2.1.3", "moved IMU");
    fs::remove_all(sys / "1-2.1.1");
    check(rejects() && single_rejects(&UsbRoles::remote) && single(&UsbRoles::imu).tty == dev / "ttyUSB0",
          "absent RC blocked IMU reopen or allowed full startup");
    device(sys / "1-2.9.1", "1a86", "7523", "8134", "ttyUSB1");
    check(single_rejects(&UsbRoles::remote), "accepted a role on a different hub");
    bool wrong_address = false;
    try { discover_serial_role("bound", "1:99", &UsbRoles::imu, sys, dev); }
    catch (const std::runtime_error&) { wrong_address = true; }
    check(wrong_address, "accepted a replacement CAN session");

    using namespace std::chrono_literals;
    auto clock = std::chrono::steady_clock::time_point{};
    const auto begin = clock;
    UsbRoles ready;
    unsigned reports = 0;
    auto wait = [&](bool managed, bool cancel, bool replug) {
        return wait_for_usb_roles(ready, managed, discover, [&] { return cancel && clock - begin >= 6s; },
            [&] { return clock; }, [&](auto until) {
                check(until > clock && until - clock <= 300ms, "unbounded or spinning discovery");
                clock = until;
                if (replug && clock - begin >= 125s)
                    device(sys / "1-2.1.1", "1a86", "7523", "8134", "ttyUSB1");
                check(clock - begin < 127s, "did not resume after replug");
            }, [&](const char*) { ++reports; });
    };
    bool expired = false;
    try { wait(false, false, false); } catch (const std::runtime_error&) { expired = true; }
    check(expired && clock - begin == 4s, "manual discovery must remain bounded");
    clock = begin;
    check(!wait(true, true, false), "stop request ignored while waiting for USB");
    clock = begin;
    reports = 0;
    check(wait(true, false, true) && reports == 31 && ready.remote.tty == dev / "ttyUSB1",
          "managed discovery failed to survive 125 seconds with missing RC");
    device(sys / "1-2.1.2", "1a86", "7523", "0264", "ttyUSB0");
    check(rejects(), "duplicate IMU");
    check(single_rejects(&UsbRoles::imu), "ambiguous single IMU accepted");
    std::ofstream(sys / "1-2.1.2" / "bcdDevice") << "8134";
    check(rejects(), "duplicate RC");
    check(single_rejects(&UsbRoles::remote), "ambiguous single RC accepted");
    std::ofstream(sys / "1-2.1.2" / "bcdDevice") << "0000";
    check(!discover().dedicated_hub, "unknown device must block a grouped reset");
    std::ofstream(sys / "1-2.1.4" / "serial") << "different";
    check(rejects(), "different CAN serial");
    check(single_rejects(&UsbRoles::imu), "single role accepted wrong CAN");
}
}

int main() {
    const auto directory = fs::temp_directory_path() /
        ("direct-usb-role-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    if (!fs::create_directory(directory))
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
