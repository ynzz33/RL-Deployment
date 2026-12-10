// 绑定设备身份，后台接收事件，并在发送边界执行最终检查。
#include "live_devices.hpp"
#include "dm_can_receiver.hpp"
#include "serial.hpp"
#include "hi229.hpp"
#include "dr16.hpp"
#include "diagnostics/async_recorder.hpp"
#include "runtime/motor_frame_kind.hpp"
#include "io/can/usb_identity.hpp"
#include <atomic>
#include <chrono>
#include <filesystem>
#include <stdexcept>
#include <thread>
#include <sys/file.h>
#ifdef __linux__
#include <sys/stat.h>
#endif
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>

namespace direct::control {
namespace {
int64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

constexpr uint8_t hip_channel = 0, wheel_channel = 1;

bool same_serial_device(const std::string& first, const std::string& second) {
#ifdef __linux__
    struct stat a{}, b{};
    if (::stat(first.c_str(), &a) != 0 || ::stat(second.c_str(), &b) != 0)
        throw std::runtime_error("Cannot resolve both serial device paths");
    // 字符设备的两个独立节点也可能指向同一个设备号。
    if (S_ISCHR(a.st_mode) && S_ISCHR(b.st_mode))
        return a.st_rdev == b.st_rdev;
    return a.st_dev == b.st_dev && a.st_ino == b.st_ino;
#else
    return std::filesystem::equivalent(first, second);
#endif
}

class DeviceLock {
public:
    explicit DeviceLock(const std::string& serial) {
        if (serial.empty() ||
            serial.find_first_not_of("0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz") !=
                std::string::npos)
            throw std::invalid_argument("Invalid USB serial identity");
        const auto path = "/tmp/jetson-direct-" + serial + ".lock";
        fd_ = ::open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
        if (fd_ < 0 || flock(fd_, LOCK_EX | LOCK_NB) != 0) {
            if (fd_ >= 0)
                ::close(fd_);
            throw std::runtime_error("USB role already owned: " + serial);
        }
    }

    ~DeviceLock() {
        if (fd_ >= 0)
            ::close(fd_);
    }

private:
    int fd_ = -1;
};

struct Event {
    enum class Kind {
        Motor,
        Imu,
        Remote,
        ImuReset,
        RemoteReset
    } kind = Kind::Motor;
    DmCanFrame motor{};
    ImuSample imu{};
    Dr16Sample remote{};
    int64_t received_ns = 0;
    uint64_t generation = 0;
};
}

struct LiveDevices::Impl {
    LiveDeviceConfig options;
    DeviceLock can_lock;
    std::string can_address;
    const std::atomic<bool>* stop;
    DmCanReceiver can;
    Serial imu_serial, remote_serial;
    Hi229 imu_decoder;
    Dr16 remote_decoder;
    LiveInput input;
    SpscQueue<Event, 2048> events;
    int can_index = -1;
    std::atomic<bool> stopping{false}, io_fault{false};
    std::atomic<DeviceFaultSource> first_fault{DeviceFaultSource::None};
    ReceiveEpoch imu_epoch, remote_epoch;
    std::atomic<ReceiveLinkState> imu_state{ReceiveLinkState::WaitingValid},
        remote_state{ReceiveLinkState::WaitingValid};
    std::atomic<uint64_t> imu_generation{0}, remote_generation{0}, imu_reopens{0}, remote_reopens{0},
        imu_errors{0}, remote_errors{0};
    uint64_t accepted_imu_generation = 0, accepted_remote_generation = 0;
    int64_t imu_timeout_ns, remote_timeout_ns;
    std::thread worker;
    bool enabling = false;
    Status send_failure = Status::TransportFault;
    SendDetail last_send{};

    explicit Impl(const LiveDeviceConfig& config,
                  const ChassisConfig& chassis,
                  const std::atomic<bool>* stop_flag)
        : options(config), can_lock(config.can_serial), can_address(dual_can_usb_address(config.can_serial)),
          stop(stop_flag), input(chassis), imu_timeout_ns(chassis.imu_timeout_ns),
          remote_timeout_ns(chassis.remote_timeout_ns) {
        if (same_serial_device(config.imu_device, config.rc_device))
            throw std::invalid_argument("IMU and RC must use different serial devices");
        std::string error;
        if (!imu_serial.open(config.imu_device, 921600, false, error))
            throw std::runtime_error("IMU: " + error);
        if (!remote_serial.open(config.rc_device, 100000, true, error))
            throw std::runtime_error("DR16: " + error);
        const int count = can.discover(error, DmCanReceiver::DeviceType::Dual);
        if (count != 1)
            throw std::runtime_error(
                count < 0 ? error : "This chassis entry requires exactly one dual-channel USB2FDCAN");
        can_index = can.index_for_serial(config.can_serial, error);
        if (can_index < 0)
            throw std::runtime_error(error);
        // 总线配置不符时拒绝接入，保留设备原有物理设置。
        if (!can.start_devices(
                {{can_index, DmCanReceiver::ChannelProfile::Fd1M4M, hip_channel},
                 {can_index, DmCanReceiver::ChannelProfile::DjiClassicCompatible, wheel_channel}},
                error))
            throw std::runtime_error("Chassis buses: " + error);
        worker = std::thread(&Impl::receive, this);
    }

    ~Impl() {
        stopping = true;
        if (worker.joinable())
            worker.join();
    }

    void fail(DeviceFaultSource source) noexcept {
        auto expected = DeviceFaultSource::None;
        first_fault.compare_exchange_strong(expected, source);
        io_fault.store(true);
    }

    void push(const Event& event) {
        if (!events.push(event))
            fail(DeviceFaultSource::Queue);
    }

    void reset_serial(bool imu) {
        Event reset{};
        reset.kind = imu ? Event::Kind::ImuReset : Event::Kind::RemoteReset;
        reset.generation = imu ? imu_epoch.generation() : remote_epoch.generation();
        push(reset);
        if (imu)
            imu_decoder.reset();
        else
            remote_decoder.reset();
    }

    void publish_links() noexcept {
        imu_state.store(imu_epoch.state());
        remote_state.store(remote_epoch.state());
        imu_generation.store(imu_epoch.generation());
        remote_generation.store(remote_epoch.generation());
    }

    void receive_serial(bool imu) {
        // 处理重连时机和协议失效，读取字节后按 IMU/遥控类型解析并入队。
        if (stopping.load() || (stop && stop->load(std::memory_order_acquire)))
            return;
        auto& port = imu ? imu_serial : remote_serial;
        auto& epoch = imu ? imu_epoch : remote_epoch;
        const auto current = now_ns();
        std::string error;
        if (epoch.state() == ReceiveLinkState::Disconnected) {
            if (!epoch.retry_due(current))
                return;
            if (imu)
                ++imu_reopens;
            else
                ++remote_reopens;
            const bool opened =
                port.open(imu ? options.imu_device : options.rc_device, imu ? 921600 : 100000, !imu, error);
            epoch.reopened(opened, now_ns());
            publish_links();
            return;
        }
        // 协议中断使接收流失效，但不反复重开仍可正常访问的串口。
        if (epoch.expire(current, imu ? imu_timeout_ns : remote_timeout_ns))
            reset_serial(imu);
        uint8_t bytes[512];
        const auto count = port.read(bytes, sizeof bytes, 0, error);
        if (count < 0) {
            fail(imu ? DeviceFaultSource::ImuSerial : DeviceFaultSource::RemoteSerial);
            if (imu)
                ++imu_errors;
            else
                ++remote_errors;
            port.close();
            epoch.disconnected(now_ns());
            reset_serial(imu);
            publish_links();
            return;
        }
        if (count > 0) {
            const int64_t received = now_ns();
            if (imu)
                imu_decoder.feed(bytes, std::size_t(count), [&](const ImuSample& sample) {
                    epoch.valid(received);
                    Event event{};
                    event.kind = Event::Kind::Imu;
                    event.imu = sample;
                    event.received_ns = received;
                    event.generation = epoch.generation();
                    push(event);
                });
            else
                remote_decoder.feed(bytes, std::size_t(count), [&](const Dr16Sample& sample) {
                    epoch.valid(received);
                    Event event{};
                    event.kind = Event::Kind::Remote;
                    event.remote = sample;
                    event.received_ns = received;
                    event.generation = epoch.generation();
                    push(event);
                });
        }
        publish_links();
    }

    void collect() {
        for (auto& frame : can.take_frames()) {
            if (frame.device_index != can_index || frame.channel > wheel_channel ||
                frame.can_fd != (frame.channel == hip_channel)) {
                fail(DeviceFaultSource::CanFormat);
                continue;
            }
            if (frame.direction_raw)
                continue; // 本地发送完成不算电机反馈；将双路物理通道映射为髋/轮解码角色。
            frame.device_index = frame.channel == hip_channel ? 0 : 1;
            frame.channel = 0;
            Event event{};
            event.kind = Event::Kind::Motor;
            event.motor = frame;
            push(event);
        }
        const auto stats = can.stats();
        if (stats.errors || stats.queue_drops || stats.invalid)
            fail(DeviceFaultSource::CanDriver);
    }

    void receive() {
        auto identity_check = std::chrono::steady_clock::now();
        try {
            while (!stopping.load() && !(stop && stop->load(std::memory_order_acquire))) {
                collect();
                receive_serial(true);
                receive_serial(false);
                if (std::chrono::steady_clock::now() >= identity_check) {
                    if (dual_can_usb_address(options.can_serial) != can_address) {
                        fail(DeviceFaultSource::UsbIdentity);
                        return;
                    }
                    identity_check = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
                }
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        } catch (...) {
            fail(DeviceFaultSource::ReceiverException);
        }
    }
};

LiveDevices::LiveDevices(const LiveDeviceConfig& config,
                         const ChassisConfig& chassis,
                         const std::atomic<bool>* stop)
    : impl_(std::make_unique<Impl>(config, chassis, stop)) {
}

LiveDevices::~LiveDevices() = default;

void LiveDevices::reset_leg_length(float value) {
    impl_->input.reset_leg_length(value);
}

bool LiveDevices::failed() const {
    return impl_->io_fault.load();
}

Status LiveDevices::failure_status() const noexcept {
    return impl_->send_failure;
}

SendDetail LiveDevices::last_send_detail() const noexcept {
    return impl_->last_send;
}

uint64_t LiveDevices::received_motor_frames() const {
    return impl_->input.motor_frames();
}

LiveDeviceDiagnostics LiveDevices::diagnostics() const noexcept {
    const auto& x = *impl_;
    LiveDeviceDiagnostics result;
    result.valid = true;
    result.fault_latched = x.io_fault.load();
    result.first_fault = x.first_fault.load();
    result.imu_state = x.imu_state.load();
    result.remote_state = x.remote_state.load();
    result.imu_generation = x.imu_generation.load();
    result.remote_generation = x.remote_generation.load();
    result.imu_reopen_attempts = x.imu_reopens.load();
    result.remote_reopen_attempts = x.remote_reopens.load();
    result.imu_serial_errors = x.imu_errors.load();
    result.remote_serial_errors = x.remote_errors.load();
    return result;
}

bool LiveDevices::read(int64_t now, ControlInput& result) {
    // 1. 消费接收队列，按会话代次更新或清除对应输入。
    auto& x = *impl_;
    Event event{};
    for (unsigned n = 0; n < 2048 && x.events.pop(event); ++n) {
        switch (event.kind) {
        case Event::Kind::Motor:
            x.input.motor(event.motor);
            break;
        case Event::Kind::Imu:
            if (event.generation < x.accepted_imu_generation)
                break;
            if (event.generation > x.accepted_imu_generation)
                x.input.invalidate_imu();
            x.accepted_imu_generation = event.generation;
            x.input.imu(event.imu, event.received_ns);
            break;
        case Event::Kind::Remote:
            if (event.generation < x.accepted_remote_generation)
                break;
            if (event.generation > x.accepted_remote_generation)
                x.input.invalidate_remote();
            x.accepted_remote_generation = event.generation;
            x.input.remote(event.remote, event.received_ns);
            break;
        case Event::Kind::ImuReset:
            x.accepted_imu_generation = std::max(x.accepted_imu_generation, event.generation);
            x.input.invalidate_imu();
            break;
        case Event::Kind::RemoteReset:
            x.accepted_remote_generation = std::max(x.accepted_remote_generation, event.generation);
            x.input.invalidate_remote();
            break;
        }
    }
    // 2. 传播通信故障，以当前时刻生成反馈和操作请求。
    if (x.io_fault.load()) {
        x.input.invalidate_transport();
        x.input.invalidate_remote();
        x.input.invalidate_imu();
    }
    // 接收事件可能晚于本拍起点到达，快照使用重新获取的当前时刻。
    now = std::max(now, now_ns());
    result.feedback = x.input.snapshot(now);
    result.request = x.input.request(now, x.options.rc_verified, x.options.normal_pose_confirmed);
    return true;
}

bool LiveDevices::send(const MotorFrame& frame) noexcept {
    // 1. 识别使能/撤出帧，检查停止、反馈和故障锁存。
    auto& x = *impl_;
    x.last_send = {true, false, SendReason::InputRejected};
    const auto reject = [&](Status status, SendReason reason) {
        x.send_failure = status;
        x.last_send.reason = reason;
        return false;
    };
    const bool enable = dm_state_frame(frame, 0xfc);
    const bool withdrawing = withdrawal_frame(frame);
    if (!withdrawing) {
        if (x.stop && x.stop->load(std::memory_order_acquire))
            return reject(Status::Stopped, SendReason::Stopped);
        x.send_failure = x.io_fault.load() ? Status::TransportFault : x.input.output_status(now_ns(), enable);
        if (x.send_failure != Status::Running) {
            if (x.io_fault.load())
                x.last_send.reason = SendReason::LatchedFault;
            return false;
        }
    }
    x.send_failure = Status::TransportFault;
    // 2. 髋通道使用 FD，发送前更新使能请求并再次检查停止条件。
    if (frame.bus == BusRole::Hips) {
        if (enable && x.io_fault.load())
            return reject(Status::TransportFault, SendReason::LatchedFault);
        if (enable && !x.enabling) {
            x.input.begin_enable(now_ns());
            x.enabling = true;
        }
        if (enable)
            x.input.hip_enable_requested(frame.id, now_ns());
        if (!enable)
            x.enabling = false;
        if (!withdrawing && x.stop && x.stop->load(std::memory_order_acquire))
            return reject(Status::Stopped, SendReason::Stopped);
        if (!withdrawing && x.io_fault.load())
            return reject(Status::TransportFault, SendReason::LatchedFault);
        x.last_send.driver_attempted = true;
        const bool accepted = x.can.send_frame(x.can_index, frame.id, frame.data, true, true, hip_channel);
        x.last_send.reason = accepted ? SendReason::Accepted : SendReason::DriverRejected;
        if (!accepted)
            x.fail(DeviceFaultSource::Send);
        return accepted;
    }
    // 3. 轮通道使用经典帧，拒绝未知总线角色并记录提交结果。
    if (frame.bus != BusRole::Wheels)
        return reject(Status::TransportFault, SendReason::InvalidBus);
    if (!withdrawing && x.stop && x.stop->load(std::memory_order_acquire))
        return reject(Status::Stopped, SendReason::Stopped);
    if (!withdrawing && x.io_fault.load())
        return reject(Status::TransportFault, SendReason::LatchedFault);
    x.last_send.driver_attempted = true;
    const bool accepted = x.can.send_frame(x.can_index, frame.id, frame.data, false, false, wheel_channel);
    x.last_send.reason = accepted ? SendReason::Accepted : SendReason::DriverRejected;
    if (!accepted)
        x.fail(DeviceFaultSource::Send);
    return accepted;
}
}
