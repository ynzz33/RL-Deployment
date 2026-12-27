// 绑定设备身份，后台接收事件，并在发送边界执行最终检查。
#include "live_devices.hpp"
#include "dm_can_receiver.hpp"
#include "io/serial/serial_receiver.hpp"
#include "hi229.hpp"
#include "dr16.hpp"
#include "diagnostics/async_recorder.hpp"
#include "runtime/feedback_deadlines.hpp"
#include "runtime/motor_frame_kind.hpp"
#include "io/can/usb_identity.hpp"
#ifdef DIRECT_NATIVE_SOCKETCAN
#include "io/can/socketcan_bus.hpp"
#include <iostream>
#include <sstream>
#endif
#include "io/usb_roles.hpp"
#include <atomic>
#include <cerrno>
#include <chrono>
#include <filesystem>
#include <mutex>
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
}

struct LiveDevices::Impl {
    LiveDeviceConfig options;
    DeviceLock can_lock;
    std::string can_address;
    std::mutex address_mutex;
    const std::atomic<bool>* stop;
#ifdef DIRECT_NATIVE_SOCKETCAN
    SocketCanBus can;
    // 控制线程只在 Active 使用 Socket。Reopen 交给 CAN 接收线程独占，
    // Bound 表示新接口已绑定，等待控制线程丢弃旧队列后再开始接收。
    enum class CanOwner { Active, Reopen, Bound };
    std::atomic<CanOwner> can_owner{CanOwner::Active};
    bool monitor_can = false, verify_can_off = false, wait_can_down = false;
    int64_t tx_stalled_since = -1, can_bound_ns = -1, can_off_ns = -1;
    std::array<int64_t, 4> can_disable_ns{};
    std::atomic<bool> closed_healthy_link{false};
    // 5800H：双路共用一个 USB OUT 端点，跨控制拍、跨撤力批次保持提交间距。
    int64_t next_tx_ns = 0;
    unsigned slot = 0;
    int64_t hip_tx_timeout_ns = 0, wheel_tx_timeout_ns = 0;
    bool tx_stalled = false, awaiting_withdrawal = false;
    uint64_t withdrawal_epoch = 0;
    std::atomic<uint64_t> tx_incidents{0};
#else
    DmCanReceiver can;
#endif
    SerialReceiver<Hi229, ImuSample> imu;
    SerialReceiver<Dr16, Dr16Sample> remote;
    LiveInput input;
    SpscQueue<DmCanFrame, 2048> events;
    int can_index = -1;
    std::atomic<bool> stopping{false};
    std::atomic<bool> receiver_stopped{false};
    std::atomic<bool> usb_lost{false};
    DualSerialRecovery serial_recovery;
    bool monitor_serial = false, serial_restart = false;
    int64_t restart_requested_ns = -1;
    std::array<int64_t, 4> restart_disable_ns{};
    bool terminal_reported = false;
    std::atomic<DeviceFaultSource> first_fault{DeviceFaultSource::None};
    std::atomic<DeviceFaultSource> last_fault{DeviceFaultSource::None};
    std::atomic<uint64_t> transport_fault_epoch{0};
    std::atomic<uint64_t> withdrawn_epoch{0};
    uint64_t observed_fault_epoch = 0;
    int64_t retry_withdrawal_ns = 0;
    unsigned withdrawal_attempt = 0;
    std::atomic<uint64_t> can_errors{0}, can_drops{0}, can_invalid{0};
    std::atomic<uint64_t> can_clock_steps{0}, can_clock_discards{0};
    std::atomic<uint64_t> can_invalid_format{0}, can_timestamp_missing{0}, can_timestamp_invalid{0};
    std::atomic<int> can_last_invalid_role{-1};
    std::thread worker;
    Status send_failure = Status::TransportFault;
    SendDetail last_send{};

    explicit Impl(const LiveDeviceConfig& config,
                  const ChassisConfig& chassis,
                  const std::atomic<bool>* stop_flag)
        : options(config), can_lock(config.can_serial), can_address(dual_can_usb_address(config.can_serial)),
          stop(stop_flag),
          imu({config.imu_device, 921600, false, chassis.serial_timeout_ns, DeviceFaultSource::ImuSerial,
               &UsbRoles::imu, false}),
          remote({config.rc_device, 100000, true, chassis.serial_timeout_ns, DeviceFaultSource::RemoteSerial,
                  &UsbRoles::remote, true}),
          input(chassis) {
#ifdef DIRECT_NATIVE_SOCKETCAN
        hip_tx_timeout_ns = chassis.active_dm_timeout_ns;
        wheel_tx_timeout_ns = chassis.dji_timeout_ns;
#endif
        if (!options.auto_usb && same_serial_device(config.imu_device, config.rc_device))
            throw std::invalid_argument("IMU and RC must use different serial devices");
        const auto open_initial = [&](auto& receiver, const char* label) {
            std::string error;
            if (open_serial(receiver, error, true))
                return;
            const std::string message = label + error;
#ifdef DIRECT_NATIVE_SOCKETCAN
            throw SocketCanStartupRetry(message);
#else
            throw std::runtime_error(message);
#endif
        };
        open_initial(imu, "IMU: ");
        open_initial(remote, "DR16: ");
        // 恢复进程必须先完成新总线的归零、失能和新反馈验收。
        if (config.recovering_usb)
            ++transport_fault_epoch;
        try {
            open_can();
            if (!same_can_session()) {
                usb_lost = true;
                throw std::runtime_error("CAN identity changed during startup");
            }
            start_serial(imu);
            start_serial(remote);
            worker = std::thread(&Impl::receive, this);
        } catch (...) {
            stopping = true;
            join_workers();
            if (usb_lost.load() || !same_can_session())
                retire_transport();
            throw;
        }
    }

    std::string current_can_address() {
        std::lock_guard<std::mutex> lock(address_mutex);
        return can_address;
    }

    // 每次重开都重新取设备身份；打开期间发生换口或重新枚举时作废该次绑定。
    template <class Receiver>
    bool open_serial(Receiver& receiver, std::string& error, bool initial = false) {
        auto& port = receiver.port;
        const auto& endpoint = receiver.config;
        auto& failed = receiver.open_failed;
        failed = false;
        const auto open = [&](const std::string& path) {
            errno = 0;
            if (port.open(path, endpoint.baud, endpoint.even_parity, error))
                return true;
            const auto code = errno;
            failed = code == EIO || code == ETIMEDOUT;
            return false;
        };
        if (!options.auto_usb)
            return open(endpoint.path);
        try {
            const auto resolve = [&]() -> UsbRole {
                if (!initial)
                    return discover_serial_role(options.can_serial, current_can_address(), endpoint.role);
                const auto roles = discover_usb_roles(options.can_serial);
                if (roles.can.address != current_can_address())
                    throw std::runtime_error("CAN address changed during serial discovery");
                return roles.*endpoint.role;
            };
            const auto selected = resolve();
            if (!open(selected.tty))
                return false;
            const auto current = resolve();
            if (current.sys != selected.sys || current.address != selected.address ||
                current.tty != selected.tty)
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
        can.set_reject_queue(options.can_rejects);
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
                error,
                true))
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
        imu.join();
        remote.join();
    }

    void stop_receiver() {
        if (stopping.exchange(true))
            return;
#ifdef DIRECT_NATIVE_SOCKETCAN
        // 仅在控制循环退出后有界等待最后的归零与失能回显，不在控制拍里阻塞。
        const auto deadline = now_ns() + std::max(hip_tx_timeout_ns, wheel_tx_timeout_ns);
        while (can_owner.load() == CanOwner::Active && !usb_lost.load() && can.has_pending() && now_ns() < deadline) {
            collect_tx(now_ns());
            if (can.has_pending())
                std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
        if (can_owner.load() == CanOwner::Active && can.has_pending())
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
#ifndef DIRECT_NATIVE_SOCKETCAN
        receiver_stopped = true;
#endif
    }

    bool io_fault() const noexcept {
#ifdef DIRECT_NATIVE_SOCKETCAN
        if (can_owner.load() != CanOwner::Active || verify_can_off || usb_lost.load() ||
            (!can.healthy() && !closed_healthy_link.load()))
            return true;
#endif
        return receiver_stopped.load() || transport_fault_epoch.load() != withdrawn_epoch.load();
    }

    template <class Receiver>
    void start_serial(Receiver& receiver) {
        receiver.start(
            [this] { return stopping.load() || receiver_stopped.load() || (stop && stop->load()); },
            [this, &receiver](std::string& error) { return open_serial(receiver, error); },
            [this, &receiver] {
                return options.serial_timeout_probe &&
                       options.serial_timeout_probe(options.can_serial, current_can_address(),
                                                    receiver.config.role == &UsbRoles::imu);
            },
            [this](DeviceFaultSource source) {
                fail(source);
                if (source == DeviceFaultSource::ReceiverException)
                    receiver_stopped = true;
            });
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
            auto motor = frame;
            motor.device_index = frame.channel == hip_channel ? 0 : 1;
            motor.channel = 0;
            if (!events.push(motor))
                fail(DeviceFaultSource::Queue);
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

#ifdef DIRECT_NATIVE_SOCKETCAN
    // 仅 CAN 接收线程执行。旧 Socket 不再交给控制线程，缺设备期间按退避持续查找。
    void reopen_can() {
        can.close();
        recovery_timing::RetryBackoff retry;
        unsigned attempts = 0;
        const auto cancelled = [&] {
            return stopping.load() || receiver_stopped.load() || (stop && stop->load());
        };
        while (!cancelled()) {
            ++attempts;
            try {
                const auto address = dual_can_usb_address(options.can_serial);
                can.open(options.can_serial, address, options.hip_dev_id, options.configure_can);
                if (cancelled()) {
                    can.close();
                    return;
                }
                {
                    std::lock_guard<std::mutex> lock(address_mutex);
                    can_address = address;
                }
                std::cerr << "D16 CAN rebind complete attempts=" << attempts
                          << " epoch=" << transport_fault_epoch.load() << " awaiting disabled feedback\n";
                can_owner.store(CanOwner::Bound);
                return;
            } catch (const std::exception& error) {
                can.close();
                if (attempts == 1 || attempts % 100 == 0)
                    std::cerr << "D16 CAN rebind attempt=" << attempts << " error=" << error.what() << '\n';
            }
            const auto deadline = std::chrono::steady_clock::now() + retry.delay();
            retry.advance();
            while (!cancelled() && std::chrono::steady_clock::now() < deadline)
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    // 仅控制线程调用，不在实时拍内关闭接口、等待线程或查询 sysfs。
    void service_can(int64_t now) {
        if (can_owner.load() == CanOwner::Bound) {
            DmCanFrame stale{};
            while (events.pop(stale)) {
                // Bound 阶段接收线程暂停发布，队列中只有旧会话数据。
            }
            input.reset_can_feedback();
            can_disable_ns.fill(-1);
            can_bound_ns = now_ns();
            tx_stalled = awaiting_withdrawal = false;
            tx_stalled_since = -1;
            withdrawal_attempt = 0;
            retry_withdrawal_ns = 0;
            usb_lost = false;
            can_owner.store(CanOwner::Active);
        }
        if (can_owner.load() != CanOwner::Active)
            return;
        if (can.removed())
            mark_usb_lost();
        if (!usb_lost.load())
            collect_tx(now);
        if (!monitor_can || receiver_stopped.load() || (stop && stop->load()))
            return;
        // 先保留普通回显和 Bus-Off 的原有恢复路径。接口仍健康但旧窗口
        // 连续堵塞 500 ms 时，重建两个 Socket 通道，禁止原地清除确认记录。
        if (!tx_stalled || !can.healthy())
            tx_stalled_since = -1;
        else if (tx_stalled_since < 0)
            tx_stalled_since = now;
        const bool stuck = tx_stalled_since >= 0 &&
                           now - tx_stalled_since >= recovery_timing::ns(recovery_timing::can_stall_rebind);
        if (!usb_lost.load() && !stuck)
            return;
        ++transport_fault_epoch;
        verify_can_off = wait_can_down = true;
        can_bound_ns = -1;
        awaiting_withdrawal = false;
        input.reset_can_feedback();
        can_owner.store(CanOwner::Reopen);
    }

    // 必须在同一次完整撤出回显之后，看到各轴晚于本轴失能提交的新反馈。
    void check_can_recovery(const FeedbackFrame& f) {
        if (can_owner.load() != CanOwner::Active || usb_lost.load() || !can.healthy())
            return;
        if (verify_can_off) {
            if (awaiting_withdrawal || can.has_pending() || tx_stalled || f.hip_fault_confirmed ||
                transport_fault_epoch.load() != withdrawn_epoch.load())
                return;
            for (unsigned i = 0; i < 4; ++i)
                if (can_disable_ns[i] < can_bound_ns || f.motor_received_ns[i] < can_disable_ns[i] ||
                    !source_fresh(f.now_ns, f.motor_received_ns[i], hip_tx_timeout_ns) ||
                    !f.feedback_valid[i] || f.hip_status[i] != 0)
                    return;
            verify_can_off = false;
            can_off_ns = f.now_ns;
            input.require_new_switch_confirmation();
            std::cerr << "D16 CAN disabled=4/4; waiting for fresh RC DOWN\n";
        }
        if (wait_can_down && f.remote_received_ns > can_off_ns && !remote.pending() &&
            !imu.pending() && input.stop_confirmed() &&
            !io_fault() && input.output_status(f.now_ns, true) == Status::Running) {
            wait_can_down = false;
            std::cerr << "D16 CAN recovery complete; standby\n";
        }
    }
#endif

    void receive() {
#ifndef DIRECT_NATIVE_SOCKETCAN
        auto identity_check = std::chrono::steady_clock::now();
#endif
        try {
            while (!stopping.load() && !(stop && stop->load(std::memory_order_acquire))) {
#ifdef DIRECT_NATIVE_SOCKETCAN
                const auto owner = can_owner.load();
                if (owner == CanOwner::Reopen) {
                    reopen_can();
                    continue;
                }
                if (owner == CanOwner::Bound || usb_lost.load()) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }
                if (can.interface_removed()) {
                    mark_usb_lost();
                    continue;
                }
                try {
                    collect();
                } catch (const std::exception&) {
                    fail(DeviceFaultSource::ReceiverException);
                    mark_usb_lost();
                    continue;
                }
#else
                collect();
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
void LiveDevices::monitor_runtime_can() noexcept {
    impl_->monitor_can = true;
}

void LiveDevices::report_ready_rx() const noexcept {
    impl_->can.report_ready_rx();
}

void verify_socketcan_startup(LiveDevices& devices,
                              const ChassisConfig& cfg,
                              const std::atomic<bool>& stop,
                              bool recovering_usb,
                              bool wait_for_remote,
                              const StartupReport& report) {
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
    const auto report_startup = [&] {
        const auto diag = devices.diagnostics();
        const auto serial = [](const char* role, const SerialRxDiagnostics& s) {
            std::cerr << "D16 startup serial role=" << role << " rx_bytes=" << s.bytes
                      << " last_byte_ns=" << s.last_byte_ns << " decoded=" << s.decoded
                      << " decode_errors=" << s.decode_errors << " sync_skips=" << s.sync_skips
                      << " crc_errors=" << s.crc_errors << " invalid_payloads=" << s.invalid_payloads
                      << " accepted=" << s.accepted << " rejected=" << s.rejected
                      << " queue_drops=" << s.queue_drops << " open_failures=" << s.open_failures << '\n';
        };
        serial("imu", diag.imu_rx);
        serial("rc", diag.remote_rx);
        std::cerr << "D16 startup CAN clock_steps=" << diag.can_clock_steps
                  << " clock_discards=" << diag.can_clock_discards << " invalid=" << diag.can_invalid
                  << " invalid_format=" << diag.can_invalid_format << " timestamp_missing=" << diag.can_timestamp_missing
                  << " timestamp_invalid=" << diag.can_timestamp_invalid << " last_invalid_role=" << diag.can_last_invalid_role
                  << " errors=" << diag.can_errors << " drops=" << diag.can_drops << '\n';
    };
    const auto healthy = [&](const FeedbackFrame& f) {
        if (f.transport_fault || devices.failed()) {
            report_startup();
            throw SocketCanStartupRetry("D16 check: transport fault");
        }
        return feedback_deadline_status(f, cfg, false) == Status::Running && !f.imu_recovery_pending &&
               !f.hip_fault_confirmed && !f.hips_enabled;
    };
    const auto withdraw = [&] {
        TickResult end{};
        end.disable_requested = true;
        MotorOutput sender(cfg);
        const auto result = sender.apply(end, devices, &stop);
        check(!result.fault_latched && !result.interrupted && result.disable_accepted == 4 &&
                  result.zero_accepted == 5,
              "D16 check: failed 5+4 withdrawal");
    };

    // USB 重建时构造函数预置了待撤出代次。先完成该代次，不能当成新故障退出。
    if (recovering_usb) {
        const auto first = sample();
        const auto diag = devices.diagnostics();
        check(first.transport_fault && diag.transport_fault_epoch == 1 &&
                  diag.first_fault == DeviceFaultSource::None,
              "D16 check: unexpected USB recovery fault");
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
    constexpr auto readiness_window = recovery_timing::readiness;
    auto deadline = Clock::now() + readiness_window;
    auto since = Clock::now();
    for (;;) {
        const auto f = sample();
        const auto current = Clock::now();
        if (!healthy(f))
            since = current;
        if (current - since >= recovery_timing::healthy)
            break;
        if (current >= deadline) {
            const bool rc = f.remote_valid && source_fresh(f.now_ns, f.remote_received_ns, cfg.serial_timeout_ns);
            const bool imu = f.imu_valid && !f.imu_sensor_counter_fault && !f.imu_recovery_pending &&
                             source_fresh(f.now_ns, f.imu_received_ns, cfg.serial_timeout_ns);
            const bool left = source_fresh(f.now_ns, f.motor_received_ns[4], cfg.dji_timeout_ns);
            const bool right = source_fresh(f.now_ns, f.motor_received_ns[5], cfg.dji_timeout_ns);
            const auto diag = devices.diagnostics();
            report_startup();
            std::ostringstream detail;
            detail << "rc=" << rc << " imu=" << imu << " left_wheel=" << left
                   << " right_wheel=" << right << " hips_enabled=" << f.hips_enabled
                   << " hip_fault=" << f.hip_fault_confirmed << " rc_reopens=" << diag.remote_reopen_attempts
                   << " imu_reopens=" << diag.imu_reopen_attempts;
            std::cerr << "D16 startup feedback " << detail.str() << '\n';
            if (wait_for_remote && !rc && imu && left && right && !f.hip_fault_confirmed && !f.hips_enabled &&
                diag.remote_state != ReceiveLinkState::Disconnected) {
                if (report)
                    report("waiting for live RC " + detail.str());
                deadline = current + readiness_window;
            } else {
                throw SocketCanStartupRetry("D16 check: RC/IMU/wheel availability " + detail.str());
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
            const bool fresh = healthy(f);
            const auto elapsed = now_ns() - start;
            const bool clear = devices.trial_tx_clear();
            if (!fresh || elapsed > cfg.active_dm_timeout_ns) {
                std::ostringstream detail;
                detail << "D16 check: missing off state/echo pass=" << pass << " elapsed_us=" << elapsed / 1000
                       << " healthy=" << fresh << " tx_clear=" << clear;
                for (unsigned i = 0; i < 4; ++i)
                    detail << " id=0x" << std::hex << ChassisCalibration::hip_feedback_id[i] << std::dec
                           << ":new=" << (f.motor_received_ns[i] >= start) << ",state=" << unsigned(f.hip_status[i]);
                throw SocketCanStartupRetry(detail.str());
            }
            bool ready = clear;
            for (unsigned i = 0; i < 4; ++i)
                ready &= f.motor_received_ns[i] >= start && f.hip_status[i] == 0;
            if (ready)
                break;
            std::this_thread::sleep_for(std::chrono::microseconds(150));
        }
        std::cout << "D16 verify pass=" << pass
                  << " disabled=4/4 pending=0 elapsed_us=" << (now_ns() - start) / 1000 << std::endl;
    }
    devices.report_ready_rx();
    check(healthy(sample()), "D16 check: not ready");
    report_startup();
    std::cout << "D16 READY; following fresh RC switches" << std::endl;
}

std::unique_ptr<LiveDevices> start_socketcan_service(const LiveDeviceConfig& options,
                                                    const ChassisConfig& config,
                                                    const std::atomic<bool>& stop,
                                                    const StartupReport& report) {
    using namespace std::chrono;
    unsigned attempt = 0;
    auto delay = seconds(1);
    while (!stop.load()) {
        const std::string tag = "attempt=" + std::to_string(++attempt) + " ";
        report(tag + "opening devices");
        try {
            auto devices = std::make_unique<LiveDevices>(options, config, &stop);
            verify_socketcan_startup(*devices, config, stop, options.recovering_usb, true, report);
            if (stop.load())
                return {};
            report(tag + "D16 READY disabled=4/4 passes=2 pending=0");
            return devices;
        } catch (const SocketCanStartupRetry& error) {
            if (stop.load())
                break;
            // 上轮对象已析构，串口、CAN 回显和四髋确认不能跨轮复用。配置/身份异常不重试。
            report(tag + error.what() + " retry_s=" + std::to_string(delay.count()));
        }
        const auto until = steady_clock::now() + delay;
        while (!stop.load() && steady_clock::now() < until)
            std::this_thread::sleep_for(milliseconds(10));
        delay = std::min(delay * 2, seconds(8));
    }
    return {};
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
    return !impl_->io_fault() && !impl_->can.has_pending() && !impl_->awaiting_withdrawal;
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
        DmCanFrame event{};
        for (unsigned n = 0; n < 2048 && x.events.pop(event); ++n)
            if (event.host_monotonic_ns >= x.restart_requested_ns)
                x.input.motor(event);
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
    result.imu_state = x.imu.state.load();
    result.remote_state = x.remote.state.load();
    result.imu_generation = x.imu.generation.load();
    result.remote_generation = x.remote.generation.load();
    result.imu_reopen_attempts = x.imu.reopens.load();
    result.remote_reopen_attempts = x.remote.reopens.load();
    result.imu_serial_errors = x.imu.errors.load();
    result.remote_serial_errors = x.remote.errors.load();
    result.imu_rx = x.imu.diagnostics();
    result.remote_rx = x.remote.diagnostics();
    return result;
}

bool LiveDevices::read(int64_t now, ControlInput& result) {
    // 1. 消费接收队列，按会话代次更新或清除对应输入。
    auto& x = *impl_;
    if (x.terminal_reported || x.serial_restart || x.stopping.load())
        return false;
#ifdef DIRECT_NATIVE_SOCKETCAN
    x.service_can(now);
    x.slot = 0;
#endif
    std::array<DmCanFrame, 64> captured_can{};
    unsigned captured_count = 0;
    uint64_t captured_overflow = 0;
    DmCanFrame event{};
    x.input.begin_motor_batch();
    for (unsigned n = 0; n < 2048 && x.events.pop(event); ++n) {
        if (captured_count < captured_can.size())
            captured_can[captured_count++] = event;
        else
            ++captured_overflow;
        x.input.motor(event);
    }
    x.imu.consume([&] { x.input.invalidate_imu(); }, [&] { x.input.imu_reopened(); },
                  [&](const ImuSample& sample, int64_t ns) { return x.input.imu(sample, ns); });
    x.remote.consume([&] { x.input.invalidate_remote(); }, [] {},
                     [&](const Dr16Sample& sample, int64_t ns) { return x.input.remote(sample, ns); });
    // 2. 保留各路真实反馈，通信故障由独立代次阻止出力。
    // 接收事件可能晚于本拍起点到达，快照使用重新获取的当前时刻。
    now = std::max(now, now_ns());
    result.feedback = x.input.snapshot(now);
    x.input.finish_motor_batch(now);
    result.feedback.captured_can = captured_can;
    result.feedback.captured_can_count = captured_count;
    result.feedback.captured_can_overflow = captured_overflow;
    x.observed_fault_epoch = x.transport_fault_epoch.load();
    // 只有接收线程终止等不可继续的场景才在下一拍结束控制循环。
    x.terminal_reported = x.receiver_stopped.load();
    result.feedback.transport_fault |=
        x.terminal_reported || x.observed_fault_epoch != x.withdrawn_epoch.load();
#ifdef DIRECT_NATIVE_SOCKETCAN
    if (x.wait_can_down)
        x.check_can_recovery(result.feedback);
    if (x.can_owner.load() != Impl::CanOwner::Active) {
        result.feedback.transport_fault = true;
    } else if (x.verify_can_off || x.usb_lost.load() || !x.can.healthy()) {
        result.feedback.transport_fault = true;
        if (x.can.removed())
            x.mark_usb_lost();
        if (!x.monitor_can && x.usb_lost.load())
            x.terminal_reported = true;
    }
#endif
    // 通信故障期间只重试归零和失能，不重放动作。
    result.retry_withdrawal = result.feedback.transport_fault && now >= x.retry_withdrawal_ns;
    if (!result.feedback.transport_fault) {
        x.withdrawal_attempt = 0;
        x.retry_withdrawal_ns = 0;
    } else if (result.retry_withdrawal) {
        const auto delay = std::min(recovery_timing::withdrawal_retry,
                                    recovery_timing::can_delay(x.withdrawal_attempt));
        x.retry_withdrawal_ns = now + recovery_timing::ns(delay);
        if (delay < recovery_timing::withdrawal_retry)
            ++x.withdrawal_attempt;
    }
    result.feedback.imu_recovery_pending = x.imu.pending();
    result.feedback.imu_recovery_ready_ns = x.imu.ready_ns();
    result.feedback.imu_valid &= !result.feedback.imu_recovery_pending;
    result.feedback.remote_valid &= !x.remote.pending();
    bool monitor_serial = x.monitor_serial && !x.terminal_reported && !(x.stop && x.stop->load());
#ifdef DIRECT_NATIVE_SOCKETCAN
    // CAN 重建期间保留串口各自的重试，禁止并发升级到整个服务重启。
    monitor_serial &= !x.wait_can_down;
#endif
    if (monitor_serial) {
        const auto& f = result.feedback;
        const bool both_stale = !source_fresh(now, f.remote_received_ns, x.remote.config.timeout_ns) &&
                                !source_fresh(now, f.imu_received_ns, x.imu.config.timeout_ns);
        // 两路明确断开就并行探测；过期判定和撤出确认仍是升级的必要条件。
        bool paired_timeout = false;
        if (x.options.serial_timeout_probe &&
            x.imu.state.load() == ReceiveLinkState::Disconnected &&
            x.remote.state.load() == ReceiveLinkState::Disconnected) {
            const auto imu_epoch = x.imu.generation.load();
            const auto rc_epoch = x.remote.generation.load();
            x.imu.probe_requested.store(imu_epoch);
            x.remote.probe_requested.store(rc_epoch);
            paired_timeout = both_stale && imu_epoch && rc_epoch && x.imu.probe_timed_out.load() == imu_epoch &&
                             x.remote.probe_timed_out.load() == rc_epoch;
            if (paired_timeout) {
                x.imu.paired_timeout_generation.store(imu_epoch);
                x.remote.paired_timeout_generation.store(rc_epoch);
            }
        } else {
            // 任一路已重开，另一条不再为等候联合判定而推迟重试。
            if (x.imu.probe_requested.load()) {
                x.imu.paired_timeout_generation.store(0);
                x.imu.probe_requested.store(0);
            }
            if (x.remote.probe_requested.load()) {
                x.remote.paired_timeout_generation.store(0);
                x.remote.probe_requested.store(0);
            }
        }
        const auto action = x.serial_recovery.update(now, both_stale, x.imu.reopens.load(), x.remote.reopens.load(),
                                                    x.imu.open_failed.load() && x.remote.open_failed.load());
        if ((paired_timeout || action == DualSerialRecovery::Action::Restart) && !f.imu_sensor_counter_fault &&
            !f.hip_fault_confirmed && trial_tx_clear()) {
            x.serial_restart = true;
            x.restart_requested_ns = now;
            return false; // 走控制循环的统一撤出，收尾完成后才允许重建。
        }
    }
    result.request = x.input.request(now, x.options.rc_verified && !x.remote.pending(),
                                     x.options.normal_pose_confirmed);
#ifdef DIRECT_NATIVE_SOCKETCAN
    if (x.awaiting_withdrawal || x.wait_can_down)
        result.request = {};
#endif
    return true;
}

bool LiveDevices::confirm_withdrawal() noexcept {
    auto& x = *impl_;
#ifdef DIRECT_NATIVE_SOCKETCAN
    if (x.can_owner.load() != Impl::CanOwner::Active || x.usb_lost.load() || !x.can.healthy())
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

bool LiveDevices::submit_frame(const MotorFrame& input, SubmissionKind kind) noexcept {
    auto frame = input;
    return transmit(frame, kind, 4);
}

bool LiveDevices::submit_active_hip(unsigned axis, MotorFrame& frame, SubmissionKind& kind) noexcept {
    return transmit(frame, kind, axis);
}

bool LiveDevices::transmit(MotorFrame& frame, SubmissionKind& kind, unsigned active_hip) noexcept {
    // 1. 识别使能/撤出帧，检查停止、反馈和故障锁存。
    auto& x = *impl_;
    x.last_send = {true, false, SendReason::InputRejected};
    const auto reject = [&](Status status, SendReason reason) {
        x.send_failure = status;
        x.last_send.reason = reason;
        return false;
    };
    const bool enable = dm_state_frame(frame, 0xfc);
    const bool withdrawing = active_hip >= 4 && withdrawal_frame(frame);
#ifdef DIRECT_NATIVE_SOCKETCAN
    if (x.can_owner.load() != Impl::CanOwner::Active || (!withdrawing && x.wait_can_down))
        return reject(Status::TransportFault, SendReason::LatchedFault);
    if (x.can.removed())
        x.mark_usb_lost();
#endif
    if (x.can_index < 0 || x.usb_lost.load() || x.stopping.load())
        return reject(Status::TransportFault, SendReason::LatchedFault);
#ifdef DIRECT_NATIVE_SOCKETCAN
    if (!withdrawing && (x.awaiting_withdrawal || x.serial_restart))
        return reject(Status::TransportFault, SendReason::LatchedFault);
    if (x.options.paced_trial) {
        // 五帧上限仅约束原来的常规批次，撤力仍有独立的保留名额。
        const bool normal_slot = kind == SubmissionKind::Torque || kind == SubmissionKind::Enable;
        if (normal_slot) {
            if (x.slot >= 5)
                return reject(Status::TransportFault, SendReason::InputRejected);
            ++x.slot;
        }
        // 等待在最后许可复核之前。停止或故障时仍须允许专用归零、失能。
        while (now_ns() < x.next_tx_ns) {
            if (normal_slot) {
                if (x.stop && x.stop->load(std::memory_order_acquire))
                    return reject(Status::Stopped, SendReason::Stopped);
                if (x.io_fault())
                    return reject(Status::TransportFault, SendReason::LatchedFault);
            }
        }
        if (normal_slot) {
            x.collect_tx(now_ns());
            if (x.stop && x.stop->load(std::memory_order_acquire))
                return reject(Status::Stopped, SendReason::Stopped);
            if (x.io_fault() || x.usb_lost.load() || x.stopping.load() || x.awaiting_withdrawal)
                return reject(Status::TransportFault, SendReason::LatchedFault);
        }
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
        if (x.remote.pending())
            return reject(Status::RemoteTimeout, SendReason::InputRejected);
        if (x.imu.pending())
            return reject(Status::ImuTimeout, SendReason::InputRejected);
        return true;
    };
    if (!withdrawing) {
        if (!check_final_permission())
            return false;
        const auto now = now_ns();
        x.send_failure = x.input.output_status(now, enable);
        if (x.send_failure != Status::Running)
            return false;
        if (active_hip < 4)
            x.input.prepare_active_hip(active_hip, now, frame, kind);
    }
    x.send_failure = Status::TransportFault;
    // 2. 逐帧复查异步停止条件，再按总线角色提交。
    if (!withdrawing && !check_final_permission())
        return false;
    auto submit_bus = [&](bool fd, uint8_t channel) {
        x.last_send.driver_attempted = true;
        const bool accepted = x.can.send_frame(x.can_index, frame.id, frame.data, fd, fd, channel);
#ifdef DIRECT_NATIVE_SOCKETCAN
        if (x.options.paced_trial)
            x.next_tx_ns = now_ns() + 180000LL;
#endif
        x.last_send.reason = accepted ? SendReason::Accepted : SendReason::DriverRejected;
        if (!accepted)
            x.fail(DeviceFaultSource::Send);
        return accepted;
    };
    if (frame.bus == BusRole::Hips) {
        if (enable)
            x.input.hip_enable_requested(frame.id, now_ns());
#ifdef DIRECT_NATIVE_SOCKETCAN
        if ((x.serial_restart || x.verify_can_off) && dm_state_frame(frame, 0xfd)) {
            const auto& ids = ChassisCalibration::hip_control_id;
            for (unsigned i = 0; i < 4; ++i)
                if (ids[i] == frame.id) {
                    if (x.serial_restart)
                        x.restart_disable_ns[i] = now_ns();
                    if (x.verify_can_off)
                        x.can_disable_ns[i] = now_ns();
                }
        }
#endif
        return submit_bus(true, hip_channel);
    }
    // 3. 轮通道使用经典帧，拒绝未知总线角色并记录提交结果。
    if (frame.bus != BusRole::Wheels)
        return reject(Status::TransportFault, SendReason::InvalidBus);
    return submit_bus(false, wheel_channel);
}
}
