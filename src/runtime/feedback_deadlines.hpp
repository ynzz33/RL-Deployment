#pragma once
#include "control/control_types.hpp"
#include <algorithm>

namespace direct::control {
inline bool source_fresh(int64_t now, int64_t received, int64_t timeout) {
    return received >= 0 && received <= now && now - received <= timeout;
}

// 控制保护与真实发送前的最终检查共用这套反馈期限。
inline Status feedback_deadline_status(const FeedbackFrame& in,
                                       const ChassisConfig& config,
                                       bool include_dm) {
    if (in.transport_fault)
        return Status::TransportFault;
    if (!in.remote_valid || !source_fresh(in.now_ns, in.remote_received_ns, config.serial_timeout_ns))
        return Status::RemoteTimeout;
    if (in.imu_sensor_counter_fault || !in.imu_valid ||
        !source_fresh(in.now_ns, in.imu_received_ns, config.serial_timeout_ns))
        return Status::ImuTimeout;
    for (unsigned i = 4; i < 6; ++i)
        if (!source_fresh(in.now_ns, in.motor_received_ns[i], config.dji_timeout_ns))
            return Status::DjiTimeout;
    if (include_dm)
        for (unsigned i = 0; i < 4; ++i)
            if (!source_fresh(in.now_ns, in.motor_received_ns[i],
                              std::min(config.active_dm_timeout_ns, config.hip_running_limit_ns)))
                return Status::DmTimeout;
    return Status::Running;
}
}
