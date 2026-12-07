#pragma once
#include "control/control_types.hpp"
#include "dr16.hpp"
#include <array>
#include <algorithm>

namespace direct::control {
// Only new, validated receive events advance source times. Owned by the control thread.
class LiveInput {
public:
    explicit LiveInput(const ChassisConfig& config = {});
    void motor(const DmCanFrame& frame);
    void imu(const ImuSample& sample, int64_t received_ns);
    void remote(const Dr16Sample& sample, int64_t received_ns);
    void invalidate_transport();
    void invalidate_imu();
    void invalidate_remote();
    void reset_leg_length(float value){leg_length_=std::clamp(value,config_.min_leg_length,config_.max_leg_length);}
    void begin_enable(int64_t requested_ns = -1) { motors_.reset_hips(); enable_since_.fill(requested_ns); }
    void hip_enable_requested(uint32_t control_id, int64_t requested_ns);
    Status output_status(int64_t now_ns, bool enable_request) const;
    FeedbackFrame snapshot(int64_t now_ns) const;
    ControlRequest request(int64_t now_ns, bool rc_hardware_verified, bool normal_pose_confirmed);
    uint64_t motor_frames() const { return motor_frames_; }
private:
    ChassisConfig config_;
    MotorFeedbackDecoder motors_;
    ImuSample imu_{};
    Dr16Sample remote_{};
    int64_t imu_ns_ = -1, remote_ns_ = -1, request_ns_ = -1;
    float leg_length_;
    bool imu_valid_ = false, remote_valid_ = false, transport_valid_ = true;
    bool released_since_start_ = false;
    bool motor_fault_latched_ = false;
    std::array<int64_t,4> enable_since_{-1,-1,-1,-1};
    uint64_t motor_frames_ = 0;
};
}
