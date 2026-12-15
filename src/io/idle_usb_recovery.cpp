#include "idle_usb_recovery.hpp"
#include "recovery_timing.hpp"
#include "live_devices.hpp"
#include "usb_roles.hpp"
#ifdef DIRECT_NATIVE_SOCKETCAN
#include "can/socketcan_link.hpp"
#endif

#include <array>
#include <cerrno>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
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
    bool dedicated = false;
    std::array<std::string, 4> usb; // Hub, RC, CAN, IMU.
    std::array<std::string, 3> tty;
};

Topology topology(const LiveDeviceConfig& config) {
    const auto roles = discover_usb_roles(config.can_serial);
    Topology result;
    result.dedicated = roles.dedicated_hub;
    result.usb = {usb_path(roles.hub), usb_path(roles.remote.sys), usb_path(roles.can.sys), usb_path(roles.imu.sys)};
    result.tty = {roles.remote.tty, roles.can.tty, roles.imu.tty};
    if (!config.auto_usb && (!same_serial_device(config.rc_device, result.tty[0]) ||
                             !same_serial_device(config.imu_device, result.tty[2])))
        throw std::runtime_error("Configured serial paths do not match the verified IMU and RC");
    return result;
}

int standard_status(const std::string& path) {
    const FileDescriptor fd(path, O_RDWR);
    uint8_t bytes[2]{};
    usbdevfs_ctrltransfer request{};
    request.bRequestType = USB_DIR_IN | USB_TYPE_STANDARD | USB_RECIP_DEVICE;
    request.bRequest = USB_REQ_GET_STATUS;
    request.wLength = sizeof bytes;
    request.timeout = static_cast<unsigned>(recovery_timing::usb_probe.count());
    request.data = bytes;
    const auto result = ioctl(fd.get(), USBDEVFS_CONTROL, &request);
    return result == 2 ? 0 : (result < 0 ? errno : EPROTO);
}

void require_unoccupied(const Topology& devices) {
    std::vector<std::string> args{"fuser"};
    args.insert(args.end(), devices.usb.begin(), devices.usb.end());
    for (const auto& tty : devices.tty)
        if (!tty.empty())
            args.push_back(tty);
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

bool serial_usb_timed_out(const std::string& serial, const std::string& can_address, bool imu) noexcept {
    try {
        const auto roles = discover_usb_roles(serial);
        if (!roles.dedicated_hub || roles.can.address != can_address)
            return false;
        const auto& selected = imu ? roles.imu : roles.remote;
        if (standard_status(usb_path(selected.sys)) != ETIMEDOUT)
            return false;
        const auto after = discover_usb_roles(serial);
        const auto& current = imu ? after.imu : after.remote;
        return after.dedicated_hub && after.can.address == can_address && current.sys == selected.sys &&
               current.address == selected.address && current.tty == selected.tty;
    } catch (const std::exception&) {
        return false;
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
    const std::array<std::string, 6> controllers{"jetson_control_live", "jetson_control_socketcan", "lqr_bench", "jetson_rl",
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
    // 启动和运行期共用同一单次 USB 请求超时，两路并行复核。
    auto rc_status = std::async(std::launch::async, standard_status, old.usb[1]);
    const auto imu = standard_status(old.usb[3]);
    const auto rc = rc_status.get();
    log << "idle_usb_precheck rc_errno=" << rc << " imu_errno=" << imu << std::endl;
    if (rc == 0 && imu == 0)
        return false;
    if (rc != ETIMEDOUT || imu != ETIMEDOUT) {
#ifdef DIRECT_NATIVE_SOCKETCAN
        if (!config.idle_usb_reset_marker.empty() && (rc == ETIMEDOUT || imu == ETIMEDOUT))
            throw SocketCanStartupRetry("USB serial status incomplete: retry without hub reset");
#endif
        throw std::runtime_error("Both USB serial devices must time out before a grouped recovery is allowed");
    }
    const auto verified = topology(config);
    if (!old.dedicated || !verified.dedicated || verified.usb != old.usb || verified.tty != old.tty || stop.load())
        throw std::runtime_error("USB identity changed or stop requested before recovery");
    require_unoccupied(old);
#ifdef DIRECT_NATIVE_SOCKETCAN
    const auto pair = discover_can_pair(config.can_serial);
    if (usb_path(pair.adapter.sys) != verified.usb[2])
        throw std::runtime_error("Refuse hub reset: SocketCAN identity changed");
    if (!config.idle_usb_reset_marker.empty()) {
        // 自动重启保留该标记；一次启动故障只允许一次组复位。
        const int marker = ::open(config.idle_usb_reset_marker.c_str(),
                                  O_CREAT | O_EXCL | O_WRONLY | O_CLOEXEC | O_NOFOLLOW, 0600);
        if (marker < 0) {
            const int error = errno;
            if (error == EEXIST)
                throw std::runtime_error("Idle USB hub reset already attempted for this startup failure");
            throw std::system_error(error, std::generic_category(), "Record idle USB recovery attempt");
        }
        ::close(marker);
        // 已取得转换器锁并确认没有控制器或串口占用。清理由上次退出遗留的 UP 接口。
        if (config.configure_can)
            quiesce_can_links(pair);
    }
    if (inspect_can_link(pair.ports[0]).up || inspect_can_link(pair.ports[1]).up)
        throw std::runtime_error("Refuse hub reset: SocketCAN ports are active");
    log << "idle_usb_recovery CAN down verified: " << pair.ports[0].name << " " << pair.ports[1].name << std::endl;
    const auto current = topology(config);
    if (!current.dedicated || current.usb != verified.usb || current.tty != verified.tty ||
        !pair.matches(discover_can_pair(config.can_serial)))
        throw std::runtime_error("USB identity changed while quiescing CAN links");
    require_unoccupied(current);
#endif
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
        if (fresh.dedicated && fresh.usb[0] == old.usb[0] && fresh.usb[1] != old.usb[1] &&
            fresh.usb[2] != old.usb[2] && fresh.usb[3] != old.usb[3]) {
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
