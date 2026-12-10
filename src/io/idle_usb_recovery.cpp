#include "idle_usb_recovery.hpp"
#include "live_devices.hpp"

#include <array>
#include <cerrno>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <linux/usbdevice_fs.h>
#include <linux/usb/ch9.h>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <fcntl.h>
#include <unistd.h>
#include <thread>
#include <vector>

namespace direct::control {
namespace {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
constexpr auto external_hub = "1-2.1";
constexpr auto prefix = "/dev/serial/by-path/platform-3610000.usb-usb-0:2.1.";
const fs::path usb_sysfs = "/sys/bus/usb/devices";

class FileDescriptor {
public:
    FileDescriptor(const std::string& path, int flags) : fd_(::open(path.c_str(), flags | O_CLOEXEC, 0600)) {
        if (fd_ < 0)
            throw std::system_error(errno, std::generic_category(), path);
    }
    ~FileDescriptor() { ::close(fd_); }
    FileDescriptor(const FileDescriptor&) = delete;
    FileDescriptor& operator=(const FileDescriptor&) = delete;
    int get() const { return fd_; }
private:
    int fd_;
};

std::string field(const fs::path& path) {
    std::ifstream stream(path);
    std::string value;
    std::getline(stream, value);
    if (value.empty())
        throw std::runtime_error("Missing USB identity: " + path.string());
    return value;
}

std::string usb_path(const fs::path& sys) {
    std::ostringstream path;
    path << "/dev/bus/usb/" << std::setfill('0') << std::setw(3) << std::stoi(field(sys / "busnum"))
         << '/' << std::setw(3) << std::stoi(field(sys / "devnum"));
    return path.str();
}

struct Topology {
    std::array<std::string, 4> usb; // Hub, RC, CAN, IMU.
    std::array<std::string, 3> tty;
};

Topology topology(const LiveDeviceConfig& config) {
    const auto hub = usb_sysfs / external_hub;
    const std::array<std::string, 3> suffix{"1", "2", "3"};
    if (field(hub / "idVendor") != "05e3" || field(hub / "idProduct") != "0608" || field(hub / "maxchild") != "4")
        throw std::runtime_error("Unverified recovery hub");
    for (const auto& entry : fs::directory_iterator(usb_sysfs)) {
        const auto name = entry.path().filename().string();
        if (name.rfind(std::string(external_hub) + '.', 0) == 0 && name.find(':') == std::string::npos &&
            name != "1-2.1.1" && name != "1-2.1.2" && name != "1-2.1.3")
            throw std::runtime_error("Unexpected device below recovery hub: " + name);
    }
    Topology result;
    result.usb[0] = usb_path(hub);
    for (unsigned i = 0; i < result.tty.size(); ++i) {
        const auto sys = usb_sysfs / (std::string(external_hub) + '.' + suffix[i]);
        const auto selected = std::string(prefix) + suffix[i] + (i == 1 ? ":1.3" : ":1.0-port0");
        if ((i == 1 && (field(sys / "idVendor") != "34b7" || field(sys / "idProduct") != "6632" ||
                        field(sys / "serial") != config.can_serial)) ||
            (i != 1 && (field(sys / "idVendor") != "1a86" || field(sys / "idProduct") != "7523" ||
                        field(sys / "bcdDevice") != (i == 0 ? "8134" : "0264"))))
            throw std::runtime_error("Unexpected device role below recovery hub: " + selected);
        result.tty[i] = fs::canonical(selected).string();
        if (!fs::is_character_file(result.tty[i]))
            throw std::runtime_error("Invalid device node: " + selected);
        result.usb[i + 1] = usb_path(sys);
    }
    if (fs::canonical(config.rc_device) != result.tty[0] || fs::canonical(config.imu_device) != result.tty[2])
        throw std::runtime_error("Configured serial ports are not on the verified recovery hub");
    return result;
}

int standard_status(const std::string& path) {
    const FileDescriptor fd(path, O_RDWR);
    uint8_t bytes[2]{};
    usbdevfs_ctrltransfer request{};
    request.bRequestType = USB_DIR_IN | USB_TYPE_STANDARD | USB_RECIP_DEVICE;
    request.bRequest = USB_REQ_GET_STATUS;
    request.wLength = sizeof bytes;
    request.timeout = 400;
    request.data = bytes;
    const auto result = ioctl(fd.get(), USBDEVFS_CONTROL, &request);
    return result == 2 ? 0 : (result < 0 ? errno : EPROTO);
}

void require_unoccupied(const Topology& devices) {
    std::vector<std::string> args{"fuser"};
    args.insert(args.end(), devices.usb.begin(), devices.usb.end());
    args.insert(args.end(), devices.tty.begin(), devices.tty.end());
    std::vector<char*> argv;
    for (auto& value : args)
        argv.push_back(value.data());
    argv.push_back(nullptr);
    const auto child = fork();
    if (child < 0)
        throw std::system_error(errno, std::generic_category(), "Checking USB device ownership");
    if (child == 0) {
        execvp(argv[0], argv.data());
        _exit(127);
    }
    int status = 0;
    pid_t result;
    do {
        result = waitpid(child, &status, 0);
    } while (result < 0 && errno == EINTR);
    if (result != child || !WIFEXITED(status) || WEXITSTATUS(status) != 1)
        throw std::runtime_error("Recovery hub or a child is in use, or ownership could not be established");
}
}

bool prepare_idle_usb(const LiveDeviceConfig& config, const std::atomic<bool>& stop, std::ostream& log) {
    if (geteuid() != 0)
        throw std::runtime_error("Idle USB recovery requires complete USB device ownership checks");
    if (config.can_serial.empty() || config.can_serial.find_first_not_of("0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz") != std::string::npos)
        throw std::invalid_argument("Invalid USB converter serial");
    const FileDescriptor lock("/tmp/jetson-direct-" + config.can_serial + ".lock", O_CREAT | O_RDWR | O_NOFOLLOW);
    struct stat info{};
    if (fstat(lock.get(), &info) != 0 || !S_ISREG(info.st_mode) || flock(lock.get(), LOCK_EX | LOCK_NB) != 0)
        throw std::runtime_error("Another controller owns the converter, or the lock is invalid");
    const auto old = topology(config);
    require_unoccupied(old);
    const std::array<std::string, 5> controllers{"jetson_control_live", "lqr_bench", "jetson_rl",
                                                   "leg_geometry_bench", "dji_dual_pulse"};
    for (const auto& entry : fs::directory_iterator("/proc")) {
        const auto pid = entry.path().filename().string();
        if (pid == std::to_string(getpid()) || pid.find_first_not_of("0123456789") != std::string::npos)
            continue;
        std::error_code error;
        const auto executable = fs::read_symlink(entry.path() / "exe", error).filename().string();
        for (const auto& controller : controllers)
            if (executable == controller || executable == controller + " (deleted)")
                throw std::runtime_error("Control process still present: " + controller);
    }
    if (stop.load())
        throw std::runtime_error("Stop requested before recovery");
    const auto rc = standard_status(old.usb[1]), imu = standard_status(old.usb[3]);
    log << "idle_usb_precheck rc_errno=" << rc << " imu_errno=" << imu << std::endl;
    if (rc == 0 && imu == 0)
        return false;
    if (rc != ETIMEDOUT || imu != ETIMEDOUT)
        throw std::runtime_error("Both USB serial devices must time out before a grouped recovery is allowed");
    if (topology(config).usb != old.usb || stop.load())
        throw std::runtime_error("USB identity changed or stop requested before recovery");
    require_unoccupied(old);
    if (stop.load())
        throw std::runtime_error("Stop requested before reset");
    const auto begin = Clock::now();
    {
        const FileDescriptor hub(old.usb[0], O_RDWR);
        if (ioctl(hub.get(), USBDEVFS_RESET, 0) < 0)
            throw std::system_error(errno, std::generic_category(), "External USB hub reset");
    }
    const auto deadline = begin + std::chrono::seconds(10);
    while (!stop.load() && Clock::now() < deadline) {
        Topology fresh;
        try {
            fresh = topology(config);
        } catch (const std::runtime_error&) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        if (fresh.usb[1] != old.usb[1] && fresh.usb[2] != old.usb[2] && fresh.usb[3] != old.usb[3]) {
            if (standard_status(fresh.usb[1]) || standard_status(fresh.usb[2]) || standard_status(fresh.usb[3]))
                throw std::runtime_error("USB device still fails status query after reset");
            log << "idle_usb_recovery reset_count=1 nodes_ready_ms="
                << std::chrono::duration<double, std::milli>(Clock::now() - begin).count() << std::endl;
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    throw std::runtime_error("USB recovery stopped or timed out");
}

}
