#pragma once
#include "control/control_types.hpp"
#include "runtime/motor_output.hpp"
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
    // sample 为原始 IMU 样本，received_ns 为主机接收单调纳秒；接受新样本时返回 true。
    bool imu(const ImuSample& sample, int64_t received_ns);
    // 仅接受有效且不倒退的遥控样本，返回值用于串口停更计时。
    bool remote(const Dr16Sample& sample, int64_t received_ns);
    void invalidate_transport();
    void invalidate_imu();

    // 仅在串口重新打开且旧输入已清空后允许建立新的传感器计数基线。
    void imu_reopened() {
        imu_valid_ = false;
        if (imu_counter_fault_) {
            imu_counter_seen_ = false;
            imu_counter_fault_ = false;
        }
    }

    void invalidate_remote();

    // 新 CAN 会话不能沿用此前的电机样本、圈数和轮询时间。
    void reset_can_feedback() {
        reset_motor_session();
        motors_.reset();
        motor_fault_event_ = false;
    }

    void require_new_switch_confirmation() {
        left_switch_ = {};
        right_switch_ = {};
    }

    bool stop_confirmed() const {
        return remote_valid_ && remote_.s1 == 2 && left_switch_.confirmed == 2;
    }

    // 撤出后丢弃跨故障的圈数和使能反馈，等待各电机的新样本。
    void reset_motor_session() {
        motors_.reset_hips();
        motors_.reset_wheel_continuity();
        enable_since_.fill(-1);
        recovery_ = {};
    }

    void reset_leg_length(float value) {
        leg_length_ = std::clamp(value, config_.min_leg_length, config_.max_leg_length);
    }

    void begin_enable(int64_t requested_ns = -1) {
        motors_.reset_hips();
        enable_since_.fill(requested_ns);
        recovery_ = {};
    }

    // 每次提交使能都重建该髋的反馈基线，拒绝早于 requested_ns 的反馈。
    void hip_enable_requested(uint32_t control_id, int64_t requested_ns);
    // 根据当前时刻和 enable_request 检查输出所需的反馈有效性。
    Status output_status(int64_t now_ns, bool enable_request) const;
    // 在普通出力许可检查之后，根据本轴反馈选择零力矩轮询或重新使能。
    void prepare_active_hip(unsigned axis, int64_t now_ns, MotorFrame& frame, SubmissionKind& kind);
    // 按 now_ns 生成反馈快照及在线/新鲜状态。
    FeedbackFrame snapshot(int64_t now_ns) const;
    // 保留上批故障到最终发送检查完成，仍在报错的轴独立阻止出力。
    void begin_motor_batch() {
        motor_fault_event_ = false;
    }
    void finish_motor_batch(int64_t now_ns) {
        remember_motor_faults(now_ns);
    }
    // 根据遥控新鲜度、硬件核验和正常姿态确认生成本拍请求。
    ControlRequest request(int64_t now_ns, bool rc_hardware_verified, bool normal_pose_confirmed);

    uint64_t motor_frames() const {
        return motor_frames_;
    }

private:
    void remember_motor_faults(int64_t now_ns);
    ChassisConfig config_;
    MotorFeedbackDecoder motors_;
    ImuSample imu_{};
    Dr16Sample remote_{};
    int64_t imu_ns_ = -1, remote_ns_ = -1;
    struct SwitchState {
        int confirmed = 0, candidate = 0;
        int64_t since_ns = -1;
        bool ready(int value, int64_t received, int64_t hold_ns) {
            if (value != candidate) {
                candidate = value;
                since_ns = received;
            }
            return value == confirmed || received - since_ns >= hold_ns;
        }
    };
    SwitchState left_switch_{}, right_switch_{};
    // 回中拨轮每次越过阈值只调一档。动作选择单独按持续拨动方向确认。
    void update_height_dial(int wheel, int64_t received, bool reset);
    int height_level_ = 0, dial_direction_ = 0;
    int64_t dial_since_ns_ = -1;
    bool dial_armed_ = false;
    static constexpr int64_t ch5_hold_ns = 500000000;
    int ch5_level_ = 0, ch5_candidate_ = 0;
    bool ch5_confirmed_ = false; // 默认中档不能作为上电或重连后的自旋请求。
    int64_t ch5_since_ns_ = -1;
    float leg_length_;
    bool imu_valid_ = false, remote_valid_ = false, transport_valid_ = true;
    bool motor_fault_event_ = false;
    std::array<int64_t, 4> fault_after_{-1, -1, -1, -1};
    bool imu_counter_seen_ = false, imu_counter_fault_ = false;
    uint64_t imu_duplicates_ = 0, imu_backwards_ = 0, imu_wraps_ = 0;
    std::array<int64_t, 4> enable_since_{-1, -1, -1, -1};
    struct HipRetry {
        int64_t first_poll = -1;
        int64_t last_enable = -1;
    };
    std::array<HipRetry, 4> recovery_{};
    uint64_t motor_frames_ = 0;
    StaticHeightCapture height_capture_;
};
}
