#pragma once
#include "runtime/control_loop.hpp"
#include "runtime/live_input.hpp"
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <atomic>
#include "io/receive_epoch.hpp"

namespace direct::control {
class CanRejectQueue;
struct LiveDeviceConfig {
    std::string can_serial, imu_device, rc_device;
    std::string idle_usb_reset_marker; // 由自启动服务运行目录提供，自动重启期间保留。
    bool rc_verified = false, normal_pose_confirmed = false;
    bool auto_usb = false;
    bool recovering_usb = false;
    bool paced_trial = false;
    int hip_dev_id = -1; // SocketCAN 必须显式提供实测的髋通道 dev_id，另一通道为轮。
    bool configure_can = false; // 仅允许启动时配置尚未 UP 的接口。
    bool (*serial_timeout_probe)(const std::string&, const std::string&, bool) = nullptr;
    CanRejectQueue* can_rejects = nullptr; // 由正式入口持有，生命周期覆盖接收线程。
};

// I/O 线程接收事件，控制线程独占 LiveInput 状态。
class LiveDevices final : public FeedbackProvider, public MotorSender {
public:
    // 按设备配置核对身份并启动接收；config 为机型参数，stop 为可选停止标志。
    LiveDevices(const LiveDeviceConfig&,
                const ChassisConfig& config = {},
                const std::atomic<bool>* stop = nullptr);
    ~LiveDevices();
    // 消费接收事件并填入 input；now_ns 为本拍时刻，失败返回 false。
    bool read(int64_t now_ns, ControlInput& input) override;
    // 重置腿长操作目标，value 单位 m。
    void reset_leg_length(float value) override;
    // 最终检查后提交 frame；true 仅表示驱动接受，详细结果由 last_send_detail 提供。
    bool send(const MotorFrame& frame) noexcept override;
    bool submit_frame(const MotorFrame& frame, SubmissionKind kind) noexcept override;
    bool submit_active_hip(unsigned axis, MotorFrame& frame, SubmissionKind& kind) noexcept override;
    bool confirm_withdrawal() noexcept override;
    Status failure_status() const noexcept override;
    SendDetail last_send_detail() const noexcept override;
    bool failed() const;
    bool trial_tx_clear() const noexcept;
    // 原 USB 会话不可用。正式 SocketCAN 运行中重建后清除，旧 SDK 仍须退出。
    bool usb_session_lost() const noexcept;
    // 启动验收通过后，常驻服务才允许将双串口持续失效升级到进程重建。
    void monitor_runtime_serial() noexcept;
    bool serial_restart_requested() const noexcept;
#ifdef DIRECT_NATIVE_SOCKETCAN
    void report_ready_rx() const noexcept;
    // 正式启动验收后启用，运行期丢失 CAN 会话只重建 CAN，不重启控制进程。
    void monitor_runtime_can() noexcept;
    // 等待退出撤出帧的驱动回显和四髋新的失能反馈，超时禁止本次组复位。
    bool verify_serial_withdrawal(const LoopStats& stats, const ChassisConfig& config);
#endif
    // 完成撤出后停止接收并复核设备身份，供日志收尾使用。
    void stop_receiver();
    // 已隔离坏句柄时，主入口需在日志落盘后直接退出，避免 SDK 后台回调与静态析构并发。
    static bool requires_process_exit() noexcept;
    uint64_t received_motor_frames() const;
    // 返回接收会话代次、串口错误及首个故障来源。
    LiveDeviceDiagnostics diagnostics() const noexcept;

private:
    bool transmit(MotorFrame& frame, SubmissionKind& kind, unsigned active_hip) noexcept;
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
#ifdef DIRECT_NATIVE_SOCKETCAN
class SocketCanStartupRetry : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

// 启动只核验设备、反馈和撤出。实际档位由控制主循环读取。
using StartupReport = std::function<void(const std::string&)>;
void verify_socketcan_startup(LiveDevices& devices, const ChassisConfig& config,
                              const std::atomic<bool>& stop, bool recovering_usb,
                              bool wait_for_remote = false, const StartupReport& report = {});

// 仅供常驻服务在首次 READY 前使用。临时 I/O 故障销毁本轮设备后退避重试，停止时返回空。
std::unique_ptr<LiveDevices> start_socketcan_service(const LiveDeviceConfig& options,
                                                    const ChassisConfig& config,
                                                    const std::atomic<bool>& stop,
                                                    const StartupReport& report);
#endif
}
