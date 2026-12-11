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
    bool confirm_withdrawal() noexcept override;
    Status failure_status() const noexcept override;
    SendDetail last_send_detail() const noexcept override;
    bool failed() const;
    uint64_t received_motor_frames() const;
    // 返回接收会话代次、串口错误及首个故障来源。
    LiveDeviceDiagnostics diagnostics() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
