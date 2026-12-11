#pragma once
#include "runtime/control_loop.hpp"
#include "runtime/live_input.hpp"
#include <memory>
#include <string>
#include <atomic>
#include "io/receive_epoch.hpp"

namespace direct::control {
struct LiveDeviceConfig {
    std::string can_serial, imu_device, rc_device;
    bool rc_verified = false, normal_pose_confirmed = false;
    bool auto_usb = false;
    bool recovering_usb = false;
    bool paced_trial = false;
    int hip_dev_id = -1; // SocketCAN 必须显式提供实测的髋通道 dev_id，另一通道为轮。
    bool configure_can = false; // 仅允许启动时配置尚未 UP 的接口。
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
    bool confirm_withdrawal() noexcept override;
    Status failure_status() const noexcept override;
    SendDetail last_send_detail() const noexcept override;
    bool failed() const;
    bool trial_tx_clear() const noexcept;
    // CAN 消失或换址后，本进程的 SDK 会话永久失效。
    bool usb_session_lost() const noexcept;
    // 完成撤出后停止接收并复核设备身份，供日志收尾使用。
    void stop_receiver();
    // 已隔离坏句柄时，主入口需在日志落盘后直接退出，避免 SDK 后台回调与静态析构并发。
    static bool requires_process_exit() noexcept;
    uint64_t received_motor_frames() const;
    // 返回接收会话代次、串口错误及首个故障来源。
    LiveDeviceDiagnostics diagnostics() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
#ifdef DIRECT_NATIVE_SOCKETCAN
// 启动只核验设备、反馈和撤出。实际档位由控制主循环读取。
void verify_socketcan_startup(LiveDevices& devices, const ChassisConfig& config,
                              const std::atomic<bool>& stop, bool recovering_usb);
#endif
}
