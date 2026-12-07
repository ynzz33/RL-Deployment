#pragma once
#include "runtime/control_loop.hpp"
#include "runtime/live_input.hpp"
#include <memory>
#include <string>
#include <atomic>

namespace direct::control {
struct LiveDeviceConfig {
    std::string can_serial, imu_device, rc_device;
    bool rc_verified=false, normal_pose_confirmed=false;
};
// One transport owner; I/O worker receives, control thread owns LiveInput.
class LiveDevices final : public FeedbackProvider, public MotorSender {
public:
    LiveDevices(const LiveDeviceConfig&, const ChassisConfig& config={}, const std::atomic<bool>* stop=nullptr);
    ~LiveDevices();
    bool read(int64_t now_ns, ControlInput& input) override;
    void reset_leg_length(float value)override;
    bool send(const MotorFrame& frame) noexcept override;
    Status failure_status() const noexcept override;
    bool failed() const;
    uint64_t received_motor_frames() const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
