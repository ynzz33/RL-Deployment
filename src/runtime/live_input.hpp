#pragma once
#include "control/control_types.hpp"
#include "dr16.hpp"
#include <array>
#include <algorithm>

namespace direct::control {
// 仅有效的新接收事件刷新源时间；状态由控制线程管理。
class LiveInput {
public:
    explicit LiveInput(const ChassisConfig& config = {});
    // 消费新电机帧，更新反馈和故障状态。
    void motor(const DmCanFrame& frame);
    // sample 为原始 IMU 样本，received_ns 为主机接收单调纳秒。
    void imu(const ImuSample& sample, int64_t received_ns);
    // sample 为遥控候选帧，received_ns 为接收单调纳秒；更新释放/投入条件。
    void remote(const Dr16Sample& sample, int64_t received_ns);
    void invalidate_transport();
    void invalidate_imu();
    void invalidate_remote();

    void reset_leg_length(float value) {
        leg_length_ = std::clamp(value, config_.min_leg_length, config_.max_leg_length);
    }

    void begin_enable(int64_t requested_ns = -1) {
        motors_.reset_hips();
        enable_since_.fill(requested_ns);
    }

    void hip_enable_requested(uint32_t control_id, int64_t requested_ns);
    // 根据当前时刻和 enable_request 检查输出所需的反馈有效性。
    Status output_status(int64_t now_ns, bool enable_request) const;
    // 按 now_ns 生成反馈快照及在线/新鲜状态。
    FeedbackFrame snapshot(int64_t now_ns) const;
    // 根据遥控新鲜度、硬件核验和正常姿态确认生成本拍请求。
    ControlRequest request(int64_t now_ns, bool rc_hardware_verified, bool normal_pose_confirmed);

    uint64_t motor_frames() const {
        return motor_frames_;
    }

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
    bool imu_counter_seen_ = false, imu_counter_fault_ = false;
    uint64_t imu_duplicates_ = 0, imu_backwards_ = 0, imu_wraps_ = 0;
    std::array<int64_t, 4> enable_since_{-1, -1, -1, -1};
    uint64_t motor_frames_ = 0;
};
}
