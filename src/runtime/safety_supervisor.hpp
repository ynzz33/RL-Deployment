#pragma once
#include "control/control_types.hpp"

namespace direct::control {
struct SafetyDecision {
    Status status = Status::Idle;
    bool permit = false, enable_requested = false, withdraw = false, fault_latched = false;
};

class SafetySupervisor {
public:
    explicit SafetySupervisor(const ChassisConfig& config = {}) : config_(config) {
    }

    // 根据本拍反馈、操作请求和 IMU 数值有效性，更新许可及故障状态。
    SafetyDecision evaluate(const FeedbackFrame&, const ControlRequest&, bool imu_numerically_valid);
    // 记录撤出原因；恢复依据新鲜输入和当前 RC 档位。
    void trip(Status reason, int64_t now_ns = -1);
    // 读取当前决策并消费一次性使能/撤出请求。
    SafetyDecision decision();
    // 数值状态重启不等于确认或清除安全故障。
    void restart_session();

    Status fault() const {
        return fault_;
    }

private:
    Status base_health(const FeedbackFrame&, bool imu_numerically_valid) const;
    bool fresh(int64_t now, int64_t received, int64_t timeout) const;
    ChassisConfig config_;
    Status fault_ = Status::Idle, status_ = Status::Idle;
    int64_t arming_since_ = -1, active_since_ = -1;
    int64_t last_now_ns_ = -1, fault_since_ns_ = -1;
    bool pending_withdraw_ = false, enable_sent_ = false;
    bool enable_requested_ = false;
    bool prearm_previous_ = false;
    bool running_lqr_ = false, require_down_ = false;
    int64_t healthy_since_ns_ = -1;
    unsigned dm_attempt_ = 0; // 仅 DM 超时后的使能确认采用退避。
};
}
