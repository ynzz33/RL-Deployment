// 绑定设备身份，后台接收事件，并在发送边界执行最终检查。
#include "live_devices.hpp"
#include "dm_can_receiver.hpp"
#include "serial.hpp"
#include "hi229.hpp"
#include "dr16.hpp"
#include "diagnostics/async_recorder.hpp"
#include "runtime/feedback_deadlines.hpp"
#include "runtime/motor_frame_kind.hpp"
#include "io/can/usb_identity.hpp"
#ifdef DIRECT_NATIVE_SOCKETCAN
#include "io/can/socketcan_bus.hpp"
#include <iostream>
#endif
#include "io/usb_roles.hpp"
#include <atomic>
#include <cerrno>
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
std::atomic<bool> retired_sdk{false};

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
        ImuOpened,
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
#ifdef DIRECT_NATIVE_SOCKETCAN
    SocketCanBus can;
    std::atomic<bool> closed_healthy_link{false};
    int64_t batch_start = 0;
    unsigned slot = 0;
    int64_t hip_tx_timeout_ns = 0, wheel_tx_timeout_ns = 0;
    bool tx_stalled = false, awaiting_withdrawal = false;
    uint64_t withdrawal_epoch = 0;
    std::atomic<uint64_t> tx_incidents{0};
#else
    DmCanReceiver can;
#endif
    Serial imu_serial, remote_serial;
    Hi229 imu_decoder;
    Dr16 remote_decoder;
    LiveInput input;
    SpscQueue<Event, 2048> events;
    // 每个串口线程独占端口和解析器，控制线程按各自的代次消费。
    SpscQueue<Event, 512> imu_events, remote_events;
    std::atomic<bool> imu_open_failed{false}, remote_open_failed{false};
    std::thread imu_worker, remote_worker;
    int can_index = -1;
    std::atomic<bool> stopping{false};
    std::atomic<bool> receiver_stopped{false};
    std::atomic<bool> usb_lost{false};
    DualSerialRecovery serial_recovery;
    bool monitor_serial = false, serial_restart = false;
    int64_t restart_requested_ns = -1;
    std::array<int64_t, 4> restart_disable_ns{};
    std::atomic<bool> reopen_silent_remote{false};
    struct SerialProbe {
        std::atomic<uint64_t> requested{0}, timed_out{0};
        uint64_t checked = 0; // 只由对应的串口线程更新。
    };
    SerialProbe imu_probe, remote_probe;
    bool terminal_reported = false;
    std::atomic<DeviceFaultSource> first_fault{DeviceFaultSource::None};
    std::atomic<DeviceFaultSource> last_fault{DeviceFaultSource::None};
    std::atomic<uint64_t> transport_fault_epoch{0};
    std::atomic<uint64_t> withdrawn_epoch{0};
    uint64_t observed_fault_epoch = 0;
    int64_t retry_withdrawal_ns = 0;
    std::atomic<uint64_t> can_errors{0}, can_drops{0}, can_invalid{0};
    std::atomic<uint64_t> can_clock_steps{0}, can_clock_discards{0};
    std::atomic<uint64_t> can_invalid_format{0}, can_timestamp_missing{0}, can_timestamp_invalid{0};
    std::atomic<int> can_last_invalid_role{-1};
    ReceiveEpoch imu_epoch, remote_epoch;
    std::atomic<ReceiveLinkState> imu_state{ReceiveLinkState::WaitingValid},
        remote_state{ReceiveLinkState::WaitingValid};
    std::atomic<uint64_t> imu_generation{0}, remote_generation{0}, imu_reopens{0}, remote_reopens{0},
        imu_errors{0}, remote_errors{0};
    std::atomic<int64_t> last_accepted_imu_ns{-1};
    std::atomic<int64_t> imu_disconnect_ns{-1};
    int64_t imu_opened_ns = -1;
    int64_t seen_imu_disconnect_ns = -1, imu_recovery_start_ns = -1, imu_recovery_ready_ns = -1;
    uint64_t accepted_imu_generation = 0, accepted_remote_generation = 0;
    int64_t imu_timeout_ns, remote_timeout_ns;
    std::thread worker;
    Status send_failure = Status::TransportFault;
    SendDetail last_send{};

    explicit Impl(const LiveDeviceConfig& config,
                  const ChassisConfig& chassis,
                  const std::atomic<bool>* stop_flag)
        : options(config), can_lock(config.can_serial), can_address(dual_can_usb_address(config.can_serial)),
          stop(stop_flag), input(chassis), imu_timeout_ns(chassis.imu_timeout_ns),
          remote_timeout_ns(chassis.remote_timeout_ns) {
#ifdef DIRECT_NATIVE_SOCKETCAN
        hip_tx_timeout_ns = chassis.active_dm_timeout_ns;
        wheel_tx_timeout_ns = chassis.dji_timeout_ns;
#endif
        if (!options.auto_usb && same_serial_device(config.imu_device, config.rc_device))
            throw std::invalid_argument("IMU and RC must use different serial devices");
        std::string error;
        for (const bool imu : {true, false}) {
            if (open_serial(imu, error))
                continue;
            const std::string message = (imu ? "IMU: " : "DR16: ") + error;
#ifdef DIRECT_NATIVE_SOCKETCAN
            throw SocketCanStartupRetry(message);
#else
            throw std::runtime_error(message);
#endif
        }
        // 恢复进程必须先完成新总线的归零、失能和新反馈验收。
        if (config.recovering_usb)
            ++transport_fault_epoch;
        try {
            open_can();
            if (!same_can_session()) {
                usb_lost = true;
                throw std::runtime_error("CAN identity changed during startup");
            }
            imu_opened_ns = now_ns();
            imu_worker = std::thread(&Impl::serial_loop, this, true);
            remote_worker = std::thread(&Impl::serial_loop, this, false);
            worker = std::thread(&Impl::receive, this);
        } catch (...) {
            stopping = true;
            join_workers();
            if (usb_lost.load() || !same_can_session())
                retire_transport();
            throw;
        }
    }

    // 每次重开都重新取设备身份；打开期间发生换口或重新枚举时作废该次绑定。
    bool open_serial(bool imu, std::string& error) {
        auto& port = imu ? imu_serial : remote_serial;
        const auto baud = imu ? 921600u : 100000u;
        auto& failed = imu ? imu_open_failed : remote_open_failed;
        failed = false;
        const auto open = [&](const std::string& path) {
            errno = 0;
            if (port.open(path, baud, !imu, error))
                return true;
            const auto code = errno;
            failed = code == EIO || code == ETIMEDOUT;
            return false;
        };
        if (!options.auto_usb)
            return open(imu ? options.imu_device : options.rc_device);
        try {
            const auto before = discover_usb_roles(options.can_serial);
            const auto& selected = imu ? before.imu : before.remote;
            if (before.can.address != can_address)
                throw std::runtime_error("CAN address changed during serial discovery");
            if (!open(selected.tty))
                return false;
            const auto after = discover_usb_roles(options.can_serial);
            const auto& current = imu ? after.imu : after.remote;
            if (current.sys != selected.sys || current.address != selected.address ||
                current.tty != selected.tty || after.can.address != can_address)
                throw std::runtime_error("USB identity changed during serial open");
            return true;
        } catch (const std::runtime_error& ex) {
            port.close();
            error = ex.what();
            return false;
        }
    }

    void open_can() {
#ifdef DIRECT_NATIVE_SOCKETCAN
        can.open(options.can_serial, can_address, options.hip_dev_id, options.configure_can);
        can_index = 0;
#else
        std::string error;
        const int count = can.discover(error, DmCanReceiver::DeviceType::Dual);
        if (count != 1)
            throw std::runtime_error(
                count < 0 ? error : "This chassis entry requires exactly one dual-channel USB2FDCAN");
        can_index = can.index_for_serial(options.can_serial, error);
        if (can_index < 0)
            throw std::runtime_error(error);
        // 总线配置不符时拒绝接入，保留设备原有物理设置。
        if (!can.start_devices(
                {{can_index, DmCanReceiver::ChannelProfile::Fd1M4M, hip_channel},
                 {can_index, DmCanReceiver::ChannelProfile::DjiClassicCompatible, wheel_channel}},
                error, true))
            throw std::runtime_error("Chassis buses: " + error);
#endif
    }

    bool same_can_session() const noexcept {
        try {
#ifdef DIRECT_NATIVE_SOCKETCAN
            return can.same_session(options.can_serial);
#else
            return dual_can_usb_address(options.can_serial) == can_address;
#endif
        } catch (...) {
            return false;
        }
    }

    void retire_transport() {
#ifdef DIRECT_NATIVE_SOCKETCAN
        can.close();
#else
        retired_sdk = true;
        can.retire_disconnected();
#endif
    }

#ifdef DIRECT_NATIVE_SOCKETCAN
    void tx_failure() noexcept {
        if (!tx_stalled) {
            tx_stalled = true;
            ++tx_incidents;
            fail(DeviceFaultSource::CanTxCompletion);
        }
        awaiting_withdrawal = false;
    }

    void collect_tx(int64_t now) noexcept {
        if (!can.poll_tx(now, hip_tx_timeout_ns, wheel_tx_timeout_ns)) {
            tx_failure();
            return;
        }
        if (can.has_pending())
            return;
        tx_stalled = false;
        if (awaiting_withdrawal) {
            if (withdrawal_epoch == transport_fault_epoch.load() && can.healthy() && !receiver_stopped.load())
                withdrawn_epoch.store(withdrawal_epoch);
            awaiting_withdrawal = false;
        }
    }
#endif

    void join_workers() {
        if (worker.joinable())
            worker.join();
        if (imu_worker.joinable())
            imu_worker.join();
        if (remote_worker.joinable())
            remote_worker.join();
    }

    void stop_receiver() {
        if (stopping.exchange(true))
            return;
#ifdef DIRECT_NATIVE_SOCKETCAN
        // 仅在控制循环退出后有界等待最后的归零与失能回显，不在控制拍里阻塞。
        const auto deadline = now_ns() + std::max(hip_tx_timeout_ns, wheel_tx_timeout_ns);
        while (can.has_pending() && !usb_lost.load() && now_ns() < deadline) {
            collect_tx(now_ns());
            if (can.has_pending())
                std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
        if (can.has_pending())
            tx_failure();
#endif
        join_workers();
        // 同时按停止和拔出，或拔出发生在下一次轮询前，也不能走正常 destroy。
        if (usb_lost.load() || !same_can_session()) {
            usb_lost = true;
            retire_transport();
        } else {
#ifdef DIRECT_NATIVE_SOCKETCAN
            // 已排空回显并停止接收。close() 会清除链路状态，收尾判定使用关闭前的结果。
            closed_healthy_link.store(can.healthy());
#endif
            can.close();
        }
    }

    ~Impl() {
        stop_receiver();
    }

    void note_fault(DeviceFaultSource source) noexcept {
        last_fault.store(source);
        auto expected = DeviceFaultSource::None;
        first_fault.compare_exchange_strong(expected, source);
    }

    void fail(DeviceFaultSource source) noexcept {
        note_fault(source);
        ++transport_fault_epoch;
    }

    void mark_usb_lost() noexcept {
        if (!usb_lost.exchange(true))
            fail(DeviceFaultSource::UsbIdentity);
        receiver_stopped = true;
    }

    bool io_fault() const noexcept {
#ifdef DIRECT_NATIVE_SOCKETCAN
        if (usb_lost.load() || (!can.healthy() && !closed_healthy_link.load()))
            return true;
#endif
        return receiver_stopped.load() || transport_fault_epoch.load() != withdrawn_epoch.load();
    }

    bool imu_recovery_pending() const noexcept {
        const auto disconnected = imu_disconnect_ns.load();
        return disconnected >= 0 && (disconnected != seen_imu_disconnect_ns || imu_recovery_ready_ns < 0);
    }

    void push(const Event& event) {
        bool accepted;
        if (event.kind == Event::Kind::Motor)
            accepted = events.push(event);
        else if (event.kind == Event::Kind::Remote || event.kind == Event::Kind::RemoteReset)
            accepted = remote_events.push(event);
        else
            accepted = imu_events.push(event);
        if (!accepted)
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

    void publish_link(bool imu) noexcept {
        if (imu) {
            imu_generation.store(imu_epoch.generation());
            imu_state.store(imu_epoch.state());
        } else {
            remote_generation.store(remote_epoch.generation());
            remote_state.store(remote_epoch.state());
        }
    }

    void serial_loop(bool imu) noexcept {
        try {
            while (!stopping.load() && !receiver_stopped.load() && !(stop && stop->load())) {
                receive_serial(imu);
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        } catch (...) {
            fail(DeviceFaultSource::ReceiverException);
            receiver_stopped = true;
        }
    }

    void receive_serial(bool imu) {
        // 处理重连时机和协议失效，读取字节后按 IMU/遥控类型解析并入队。
        if (stopping.load() || (stop && stop->load(std::memory_order_acquire)))
            return;
        auto& port = imu ? imu_serial : remote_serial;
        auto& epoch = imu ? imu_epoch : remote_epoch;
        const auto current = now_ns();
        std::string error;
        if (!imu && reopen_silent_remote.exchange(false) && epoch.state() == ReceiveLinkState::WaitingValid) {
            port.close();
            epoch.disconnected(current, 0);
            reset_serial(false);
        }
        if (imu && epoch.state() != ReceiveLinkState::Disconnected) {
            constexpr int64_t imu_reopen_silence_ns = 3000000000LL;
            const auto last_progress = std::max(imu_opened_ns, last_accepted_imu_ns.load());
            if (current - last_progress > imu_reopen_silence_ns) {
                // TTY 可保持打开却失去 USB 接收；重开只恢复收帧，不清除控制故障。
                port.close();
                epoch.disconnected(current, 0);
                reset_serial(true);
            }
        }
        if (epoch.state() == ReceiveLinkState::Disconnected) {
            auto& probe = imu ? imu_probe : remote_probe;
            const auto generation = epoch.generation();
            if (options.serial_timeout_probe && probe.checked != generation &&
                probe.requested.load() == generation && !epoch.retry_due(current)) {
                probe.checked = generation;
                if (options.serial_timeout_probe(options.can_serial, can_address, imu))
                    probe.timed_out.store(generation);
                return;
            }
            if (!epoch.retry_due(current))
                return;
            probe.timed_out.store(0);
            if (imu)
                ++imu_reopens;
            else
                ++remote_reopens;
            const bool opened = open_serial(imu, error);
            const auto finished = now_ns();
            epoch.reopened(opened, finished);
            if (imu && opened) {
                imu_opened_ns = finished;
                Event restart{};
                restart.kind = Event::Kind::ImuOpened;
                restart.generation = epoch.generation();
                push(restart);
            }
            publish_link(imu);
            return;
        }
        // 先按控制超时使反馈失效；只有较长的 IMU 停更触发主动重开。
        if (epoch.expire(current, imu ? imu_timeout_ns : remote_timeout_ns))
            reset_serial(imu);
        uint8_t bytes[512];
        const auto count = port.read(bytes, sizeof bytes, 0, error);
        if (count < 0) {
            if (imu) {
                imu_disconnect_ns.store(now_ns());
                note_fault(DeviceFaultSource::ImuSerial);
                ++imu_errors;
            } else {
                fail(DeviceFaultSource::RemoteSerial);
                ++remote_errors;
            }
            epoch.disconnected(now_ns());
            reset_serial(imu);
            publish_link(imu);
            port.close();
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
        publish_link(imu);
    }

    void collect() {
        for (const auto& frame : can.take_frames()) {
            if (frame.device_index != can_index || frame.channel > wheel_channel ||
                frame.can_fd != (frame.channel == hip_channel)) {
                fail(DeviceFaultSource::CanFormat);
                continue;
            }
            if (frame.direction_raw)
                continue; // 本地发送完成不算电机反馈；将双路物理通道映射为髋/轮解码角色。
            Event event{};
            event.kind = Event::Kind::Motor;
            event.motor = frame;
            event.motor.device_index = frame.channel == hip_channel ? 0 : 1;
            event.motor.channel = 0;
            push(event);
        }
        const auto stats = can.stats();
        if (stats.clock_steps != can_clock_steps.load())
            can_clock_steps.store(stats.clock_steps);
        if (stats.clock_discards != can_clock_discards.load())
            can_clock_discards.store(stats.clock_discards);
        // 计数自打开以来累计，同一错误仅触发一次撤出。
        if (stats.errors != can_errors.load() || stats.queue_drops != can_drops.load() ||
            stats.invalid != can_invalid.load()) {
            can_errors.store(stats.errors);
            can_drops.store(stats.queue_drops);
            can_invalid_format.store(stats.invalid_format);
            can_timestamp_missing.store(stats.timestamp_missing);
            can_timestamp_invalid.store(stats.timestamp_invalid);
            can_last_invalid_role.store(stats.last_invalid_role);
            can_invalid.store(stats.invalid);
            fail(DeviceFaultSource::CanDriver);
        }
    }

    void receive() {
#ifndef DIRECT_NATIVE_SOCKETCAN
        auto identity_check = std::chrono::steady_clock::now();
#endif
        try {
            while (!stopping.load() && !(stop && stop->load(std::memory_order_acquire))) {
#ifdef DIRECT_NATIVE_SOCKETCAN
                if (can.interface_removed()) {
                    mark_usb_lost();
                    return;
                }
#endif
                collect();
#ifndef DIRECT_NATIVE_SOCKETCAN
                if (std::chrono::steady_clock::now() >= identity_check) {
                    if (!same_can_session()) {
                        mark_usb_lost();
                        return;
                    }
                    identity_check = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
                }
#endif
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        } catch (...) {
            fail(DeviceFaultSource::ReceiverException);
            receiver_stopped = true;
        }
    }
};

LiveDevices::LiveDevices(const LiveDeviceConfig& config,
                         const ChassisConfig& chassis,
                         const std::atomic<bool>* stop)
    : impl_(std::make_unique<Impl>(config, chassis, stop)) {
}

LiveDevices::~LiveDevices() = default;

#ifdef DIRECT_NATIVE_SOCKETCAN
void LiveDevices::report_ready_rx() const noexcept {
    impl_->can.report_ready_rx();
}

void verify_socketcan_startup(LiveDevices& devices,
                              const ChassisConfig& cfg,
                              const std::atomic<bool>& stop,
                              bool recovering_usb,
                              bool wait_for_remote) {
    using Clock = std::chrono::steady_clock;
    const auto check = [](bool ok, const char* why) {
        if (!ok)
            throw SocketCanStartupRetry(why);
    };
    const auto sample = [&] {
        ControlInput current{};
        check(!stop.load() && devices.read(now_ns(), current), "D16 check: stop or receiver shutdown");
        return current.feedback;
    };
    const auto report_can = [&] {
        const auto diag = devices.diagnostics();
        std::cerr << "D16 startup CAN clock_steps=" << diag.can_clock_steps
                  << " clock_discards=" << diag.can_clock_discards << " invalid=" << diag.can_invalid
                  << " invalid_format=" << diag.can_invalid_format << " timestamp_missing=" << diag.can_timestamp_missing
                  << " timestamp_invalid=" << diag.can_timestamp_invalid << " last_invalid_role=" << diag.can_last_invalid_role
                  << " errors=" << diag.can_errors << " drops=" << diag.can_drops << '\n';
    };
    const auto healthy = [&](const FeedbackFrame& f) {
        if (f.transport_fault || devices.failed()) {
            report_can();
            throw SocketCanStartupRetry("D16 check: transport fault");
        }
        return feedback_deadline_status(f, cfg, false) == Status::Running &&
               !f.imu_recovery_pending && !f.hip_fault_confirmed && !f.hips_enabled;
    };
    const auto withdraw = [&] {
        TickResult end{};
        end.disable_requested = true;
        MotorOutput sender(cfg);
        const auto result = sender.apply(end, devices, &stop);
        check(!result.fault_latched && !result.interrupted && result.disable_accepted == 4 &&
                  result.zero_accepted == 5, "D16 check: failed 5+4 withdrawal");
    };

    // USB 重建时构造函数预置了待撤出代次。先完成该代次，不能当成新故障退出。
    if (recovering_usb) {
        const auto first = sample();
        const auto diag = devices.diagnostics();
        check(first.transport_fault && diag.transport_fault_epoch == 1 &&
                  diag.first_fault == DeviceFaultSource::None, "D16 check: unexpected USB recovery fault");
        const auto start = now_ns();
        withdraw();
        while (!devices.trial_tx_clear()) {
            sample();
            check(now_ns() - start <= cfg.active_dm_timeout_ns &&
                      devices.diagnostics().first_fault == DeviceFaultSource::None,
                  "D16 check: incomplete recovery withdrawal");
            std::this_thread::sleep_for(std::chrono::microseconds(150));
        }
    }

    // 有效遥控与档位分开处理，启动阶段不发使能，不缓存投入请求。
    constexpr auto readiness_window = std::chrono::seconds(8);
    auto deadline = Clock::now() + readiness_window;
    auto since = Clock::now();
    for (;;) {
        const auto f = sample();
        const auto current = Clock::now();
        if (!healthy(f))
            since = current;
        if (current - since >= std::chrono::seconds(1))
            break;
        if (current >= deadline) {
            const bool rc = f.remote_valid && source_fresh(f.now_ns, f.remote_received_ns, cfg.remote_timeout_ns);
            const bool imu = f.imu_valid && !f.imu_sensor_counter_fault && !f.imu_recovery_pending &&
                             source_fresh(f.now_ns, f.imu_received_ns, cfg.imu_timeout_ns);
            const bool left = source_fresh(f.now_ns, f.motor_received_ns[4], cfg.dji_timeout_ns);
            const bool right = source_fresh(f.now_ns, f.motor_received_ns[5], cfg.dji_timeout_ns);
            const auto diag = devices.diagnostics();
            report_can();
            std::cerr << "D16 startup feedback rc=" << rc << " imu=" << imu << " left_wheel=" << left
                      << " right_wheel=" << right << " hips_enabled=" << f.hips_enabled
                      << " rc_reopens=" << diag.remote_reopen_attempts
                      << " imu_reopens=" << diag.imu_reopen_attempts << '\n';
            if (wait_for_remote && !rc && imu && left && right && !f.hip_fault_confirmed && !f.hips_enabled &&
                diag.remote_state != ReceiveLinkState::Disconnected) {
                deadline = current + readiness_window;
            } else {
                throw SocketCanStartupRetry("D16 check: RC/IMU/wheel availability");
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::cout << "D16 RC/IMU/wheels fresh" << std::endl;
    for (unsigned pass = 0; pass < 2; ++pass) {
        check(healthy(sample()), "D16 check: inputs changed before withdrawal");
        const auto start = now_ns();
        if (pass == 0) {
            for (const auto id : ChassisCalibration::hip_control_id) {
                MotorFrame off{};
                off.id = id;
                off.data.fill(255);
                off.data[7] = 253;
                check(devices.send(off), "D16 check: disable submit");
            }
            MotorFrame zero{};
            zero.bus = BusRole::Wheels;
            zero.id = 0x200;
            check(devices.send(zero), "D16 check: zero submit");
        } else {
            withdraw();
        }
        for (;;) {
            const auto f = sample();
            check(healthy(f) && now_ns() - start <= cfg.active_dm_timeout_ns,
                  "D16 check: missing off state/echo");
            bool ready = devices.trial_tx_clear();
            for (unsigned i = 0; i < 4; ++i)
                ready &= f.motor_received_ns[i] >= start && f.hip_status[i] == 0;
            if (ready)
                break;
            std::this_thread::sleep_for(std::chrono::microseconds(150));
        }
        std::cout << "D16 verify pass=" << pass << " disabled=4/4 pending=0 elapsed_us="
                  << (now_ns() - start) / 1000 << std::endl;
    }
    devices.report_ready_rx();
    check(healthy(sample()), "D16 check: not ready");
    report_can();
    std::cout << "D16 READY; following fresh RC switches" << std::endl;
}
#endif

void LiveDevices::reset_leg_length(float value) {
    impl_->input.reset_leg_length(value);
}

bool LiveDevices::failed() const {
    return impl_->io_fault();
}

bool LiveDevices::trial_tx_clear() const noexcept {
#ifdef DIRECT_NATIVE_SOCKETCAN
    return !impl_->can.has_pending() && !impl_->awaiting_withdrawal && !impl_->io_fault();
#else
    return false;
#endif
}

bool LiveDevices::usb_session_lost() const noexcept {
    return impl_->usb_lost.load();
}

void LiveDevices::monitor_runtime_serial() noexcept {
    impl_->monitor_serial = true;
}

bool LiveDevices::serial_restart_requested() const noexcept {
    return impl_->serial_restart;
}

#ifdef DIRECT_NATIVE_SOCKETCAN
bool LiveDevices::verify_serial_withdrawal(const LoopStats& stats, const ChassisConfig& config) {
    auto& x = *impl_;
    if (!x.serial_restart || x.restart_requested_ns < 0 || x.io_fault())
        return false;
    if (!stats.exit_zero_attempts && !stats.exit_disable_attempts) {
        // 从未投入时控制循环可能没有提交退出帧，组复位仍需显式确认失能。
        TickResult off{};
        off.disable_requested = true;
        MotorOutput output(config);
        const auto result = output.apply(off, *this, x.stop);
        if (result.zero_accepted != 5 || result.disable_accepted != 4 || result.fault_latched)
            return false;
    } else if (stats.exit_zero_accepted != 5 || stats.exit_disable_accepted != 4) {
        return false;
    }
    const auto deadline = now_ns() + config.active_dm_timeout_ns;
    while (!(x.stop && x.stop->load()) && !x.io_fault() && now_ns() < deadline) {
        x.collect_tx(now_ns());
        Event event{};
        for (unsigned n = 0; n < 2048 && x.events.pop(event); ++n)
            if (event.motor.host_monotonic_ns >= x.restart_requested_ns)
                x.input.motor(event.motor);
        const auto feedback = x.input.snapshot(now_ns());
        bool confirmed = trial_tx_clear() && !feedback.hip_fault_confirmed;
        for (unsigned i = 0; i < 4; ++i)
            confirmed &= x.restart_disable_ns[i] >= x.restart_requested_ns &&
                         feedback.motor_received_ns[i] >= x.restart_disable_ns[i] && feedback.hip_status[i] == 0;
        if (confirmed)
            return true;
        std::this_thread::sleep_for(std::chrono::microseconds(150));
    }
    return false;
}
#endif

void LiveDevices::stop_receiver() {
    impl_->stop_receiver();
}

bool LiveDevices::requires_process_exit() noexcept {
    return retired_sdk.load();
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
    result.fault_latched = x.io_fault();
    result.first_fault = x.first_fault.load();
    result.last_fault = x.last_fault.load();
    result.transport_fault_epoch = x.transport_fault_epoch.load();
    result.can_errors = x.can_errors.load();
#ifdef DIRECT_NATIVE_SOCKETCAN
    result.can_errors += x.tx_incidents.load();
#endif
    result.can_drops = x.can_drops.load();
    result.can_invalid = x.can_invalid.load();
    result.can_clock_steps = x.can_clock_steps.load();
    result.can_clock_discards = x.can_clock_discards.load();
    result.can_invalid_format = x.can_invalid_format.load();
    result.can_timestamp_missing = x.can_timestamp_missing.load();
    result.can_timestamp_invalid = x.can_timestamp_invalid.load();
    result.can_last_invalid_role = x.can_last_invalid_role.load();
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
    if (x.terminal_reported || x.serial_restart || x.stopping.load())
        return false;
#ifdef DIRECT_NATIVE_SOCKETCAN
    x.collect_tx(now);
    x.slot = 0;
#endif
    const auto imu_disconnect = x.imu_disconnect_ns.load();
    const bool new_imu_disconnect = imu_disconnect != x.seen_imu_disconnect_ns;
    if (new_imu_disconnect) {
        x.seen_imu_disconnect_ns = imu_disconnect;
        x.imu_recovery_start_ns = x.imu_recovery_ready_ns = -1;
        x.input.invalidate_imu();
    }
    Event event{};
    const auto consume = [&](const Event& event) {
        switch (event.kind) {
        case Event::Kind::Motor:
            x.input.motor(event.motor);
            break;
        case Event::Kind::Imu: {
            if (event.generation < x.accepted_imu_generation || event.received_ns <= x.seen_imu_disconnect_ns)
                break;
            if (event.generation > x.accepted_imu_generation)
                x.input.invalidate_imu();
            x.accepted_imu_generation = event.generation;
            if (x.input.imu(event.imu, event.received_ns)) {
                const auto previous = x.last_accepted_imu_ns.exchange(event.received_ns);
                if (x.seen_imu_disconnect_ns >= 0 && x.imu_recovery_ready_ns < 0) {
                    if (x.imu_recovery_start_ns < 0 ||
                        !source_fresh(event.received_ns, previous, x.imu_timeout_ns))
                        x.imu_recovery_start_ns = event.received_ns;
                    // 新代次保持一个反馈期限的连续有效样本，才开始等待遥控关闭帧。
                    if (event.received_ns - x.imu_recovery_start_ns >= x.imu_timeout_ns)
                        x.imu_recovery_ready_ns = event.received_ns;
                }
            }
            break;
        }
        case Event::Kind::Remote:
            if (event.generation < x.accepted_remote_generation)
                break;
            if (event.generation > x.accepted_remote_generation)
                x.input.invalidate_remote();
            x.accepted_remote_generation = event.generation;
            x.input.remote(event.remote, event.received_ns);
            break;
        case Event::Kind::ImuOpened:
            if (event.generation >= x.accepted_imu_generation)
                x.input.imu_reopened();
            break;
        case Event::Kind::ImuReset:
            x.accepted_imu_generation = std::max(x.accepted_imu_generation, event.generation);
            x.input.invalidate_imu();
            if (x.imu_recovery_ready_ns < 0)
                x.imu_recovery_start_ns = -1;
            break;
        case Event::Kind::RemoteReset:
            x.accepted_remote_generation = std::max(x.accepted_remote_generation, event.generation);
            x.input.invalidate_remote();
            break;
        }
    };
    for (unsigned n = 0; n < 2048 && x.events.pop(event); ++n)
        consume(event);
    for (unsigned n = 0; n < 512 && x.imu_events.pop(event); ++n)
        consume(event);
    for (unsigned n = 0; n < 512 && x.remote_events.pop(event); ++n)
        consume(event);
    // 2. 保留各路真实反馈，通信故障由独立代次阻止出力。
    // 接收事件可能晚于本拍起点到达，快照使用重新获取的当前时刻。
    now = std::max(now, now_ns());
    result.feedback = x.input.snapshot(now);
    x.observed_fault_epoch = x.transport_fault_epoch.load();
    // 最后一拍保留故障快照和撤出结果，下一拍结束控制循环。
    x.terminal_reported = x.receiver_stopped.load();
    result.feedback.transport_fault |= x.terminal_reported || x.observed_fault_epoch != x.withdrawn_epoch.load();
#ifdef DIRECT_NATIVE_SOCKETCAN
    if (!x.can.healthy()) {
        result.feedback.transport_fault = true;
        if (x.can.removed()) {
            x.mark_usb_lost();
            x.terminal_reported = true;
        }
    }
#endif
    result.retry_withdrawal = result.feedback.transport_fault && now >= x.retry_withdrawal_ns;
    if (result.retry_withdrawal)
        x.retry_withdrawal_ns = now + ReceiveEpoch::reopen_interval_ns;
    result.feedback.imu_recovery_pending = new_imu_disconnect || x.imu_recovery_pending();
    result.feedback.imu_recovery_ready_ns = x.imu_recovery_ready_ns;
    result.feedback.imu_valid &= !result.feedback.imu_recovery_pending;
    if (x.monitor_serial && !x.terminal_reported && !(x.stop && x.stop->load())) {
        const auto& f = result.feedback;
        const bool both_stale = !source_fresh(now, f.remote_received_ns, x.remote_timeout_ns) &&
                                !source_fresh(now, f.imu_received_ns, x.imu_timeout_ns);
        // 两路明确断开就并行探测；过期判定和撤出确认仍是升级的必要条件。
        bool paired_timeout = false;
        if (x.options.serial_timeout_probe &&
            x.imu_state.load() == ReceiveLinkState::Disconnected &&
            x.remote_state.load() == ReceiveLinkState::Disconnected) {
            const auto imu_epoch = x.imu_generation.load();
            const auto rc_epoch = x.remote_generation.load();
            x.imu_probe.requested.store(imu_epoch);
            x.remote_probe.requested.store(rc_epoch);
            paired_timeout = both_stale && imu_epoch && rc_epoch && x.imu_probe.timed_out.load() == imu_epoch &&
                             x.remote_probe.timed_out.load() == rc_epoch;
        }
        const auto action = x.serial_recovery.update(now, both_stale, x.imu_reopens.load(), x.remote_reopens.load(),
                                                    x.imu_open_failed.load() && x.remote_open_failed.load());
        if (!both_stale)
            x.reopen_silent_remote.store(false);
        if (action == DualSerialRecovery::Action::ReopenRemote)
            x.reopen_silent_remote.store(true);
        if ((paired_timeout || action == DualSerialRecovery::Action::Restart) && !f.imu_sensor_counter_fault &&
            !f.hip_fault_confirmed && trial_tx_clear()) {
            x.serial_restart = true;
            x.restart_requested_ns = now;
            return false; // 走控制循环的统一撤出，收尾完成后才允许重建。
        }
    }
    result.request = x.input.request(now, x.options.rc_verified, x.options.normal_pose_confirmed);
#ifdef DIRECT_NATIVE_SOCKETCAN
    if (x.awaiting_withdrawal)
        result.request = {};
#endif
    return true;
}

bool LiveDevices::confirm_withdrawal() noexcept {
    auto& x = *impl_;
#ifdef DIRECT_NATIVE_SOCKETCAN
    if (!x.can.healthy())
        return false;
#endif
    if (x.stopping.load() || x.receiver_stopped.load() || (x.stop && x.stop->load()) ||
        x.observed_fault_epoch != x.transport_fault_epoch.load())
        return false;
    x.input.reset_motor_session();
#ifdef DIRECT_NATIVE_SOCKETCAN
    // 仍按原机制检查完整的 5+4 批次，驱动确认前不放行下一轮。
    x.withdrawal_epoch = x.observed_fault_epoch;
    x.awaiting_withdrawal = true;
    x.collect_tx(now_ns());
    return !x.tx_stalled;
#else
    x.withdrawn_epoch.store(x.observed_fault_epoch);
    return true;
#endif
}

bool LiveDevices::send(const MotorFrame& frame) noexcept {
    return submit_frame(frame, SubmissionKind::Torque);
}

bool LiveDevices::submit_frame(const MotorFrame& frame, SubmissionKind kind) noexcept {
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
#ifdef DIRECT_NATIVE_SOCKETCAN
    if (x.can.removed())
        x.mark_usb_lost();
#endif
    if (x.can_index < 0 || x.usb_lost.load() || x.stopping.load())
        return reject(Status::TransportFault, SendReason::LatchedFault);
#ifdef DIRECT_NATIVE_SOCKETCAN
    if (!withdrawing && (x.awaiting_withdrawal || x.serial_restart))
        return reject(Status::TransportFault, SendReason::LatchedFault);
    // 正常帧按拍内的绝对时刻分发，撤出分支不等待。
    if (x.options.paced_trial && (kind == SubmissionKind::Torque || kind == SubmissionKind::Enable)) {
        if (!x.slot)
            x.batch_start = now_ns();
        if (x.slot >= 5)
            return reject(Status::TransportFault, SendReason::InputRejected);
        const auto deadline = x.batch_start + 180000LL * x.slot++;
        while (now_ns() < deadline) {
            if (x.stop && x.stop->load(std::memory_order_acquire))
                return reject(Status::Stopped, SendReason::Stopped);
            if (x.io_fault())
                return reject(Status::TransportFault, SendReason::LatchedFault);
        }
        x.collect_tx(now_ns());
        if (x.stop && x.stop->load(std::memory_order_acquire))
            return reject(Status::Stopped, SendReason::Stopped);
        if (x.io_fault() || x.usb_lost.load() || x.stopping.load() || x.awaiting_withdrawal)
            return reject(Status::TransportFault, SendReason::LatchedFault);
    }
    // 髋端四个名额只给失能，轮端最后一个只给撤出归零。常规零力矩轮询不得占用。
    const bool hips = frame.bus == BusRole::Hips;
    const bool wheel_stop = kind == SubmissionKind::Zero && frame.bus == BusRole::Wheels && withdrawing;
    const unsigned reserve = hips ? (dm_state_frame(frame, 0xfd) ? 0u : 4u) : (wheel_stop ? 0u : 1u);
    if (!x.can.tx_room(hips ? hip_channel : wheel_channel, reserve)) {
        x.tx_failure();
        return reject(Status::TransportFault, SendReason::TxBacklog);
    }
#else
    (void)kind;
#endif
    const auto check_final_permission = [&] {
        if (x.stop && x.stop->load(std::memory_order_acquire))
            return reject(Status::Stopped, SendReason::Stopped);
        if (x.io_fault())
            return reject(Status::TransportFault, SendReason::LatchedFault);
        if (x.imu_recovery_pending())
            return reject(Status::ImuTimeout, SendReason::InputRejected);
        return true;
    };
    if (!withdrawing) {
        if (!check_final_permission())
            return false;
        x.send_failure = x.input.output_status(now_ns(), enable);
        if (x.send_failure != Status::Running)
            return false;
    }
    x.send_failure = Status::TransportFault;
    // 2. 逐帧复查异步停止条件，再按总线角色提交。
    if (!withdrawing && !check_final_permission())
        return false;
    if (frame.bus == BusRole::Hips) {
        if (enable)
            x.input.hip_enable_requested(frame.id, now_ns());
#ifdef DIRECT_NATIVE_SOCKETCAN
        if (x.serial_restart && dm_state_frame(frame, 0xfd)) {
            const auto& ids = ChassisCalibration::hip_control_id;
            for (unsigned i = 0; i < 4; ++i)
                if (ids[i] == frame.id)
                    x.restart_disable_ns[i] = now_ns();
        }
#endif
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
    x.last_send.driver_attempted = true;
    const bool accepted = x.can.send_frame(x.can_index, frame.id, frame.data, false, false, wheel_channel);
    x.last_send.reason = accepted ? SendReason::Accepted : SendReason::DriverRejected;
    if (!accepted)
        x.fail(DeviceFaultSource::Send);
    return accepted;
}
}
