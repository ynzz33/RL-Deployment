#pragma once
#include "dm_can_receiver.hpp"
#include <array>
#include <cstdint>

namespace direct {
// 此结构由机型配置提供；解析器不自行猜测极性、零点或MIT量程。
struct HipCalibration {
    float pos_max = 0, vel_max = 0, torque_max = 0, zero = 0;
    int sign = 0;
};

struct WheelCalibration {
    float gear_ratio = 0;
    int sign = 0;
};

struct MotorProfile {
    std::array<HipCalibration, 4> hips{};
    std::array<WheelCalibration, 2> wheels{};
};

struct HipFeedback {
    uint32_t received_can_id = 0;
    uint64_t source_timestamp_raw = 0;
    std::array<uint8_t, 8> received_payload{};
    bool seen = false, continuity_valid = false, fault_pending = false, last_confirmed_enabled = false;
    uint8_t motor_id = 0, status_raw = 0, temp_mos = 0, temp_rotor = 0;
    uint16_t position_code = 0, velocity_code = 0, torque_code = 0;
    int64_t turns = 0, received_ns = 0, fault_start_ns = 0;
    float position_rad = 0, zeroed_rad = 0, continuous_rad = 0, velocity_rad_s = 0, torque_nm = 0;
    bool online(int64_t now_ns) const;
    bool fault_confirmed(int64_t now_ns) const;
    bool enabled(int64_t now_ns) const;
};

struct WheelFeedback {
    uint32_t received_can_id = 0;
    uint64_t source_timestamp_raw = 0;
    std::array<uint8_t, 8> received_payload{};
    uint16_t hardware_encoder = 0;
    int16_t hardware_current_raw = 0, hardware_rpm = 0;
    bool seen = false, continuity_valid = false;
    uint16_t encoder_code = 0;
    int16_t speed_rpm = 0, current_raw = 0;
    int8_t temperature = 0;
    int64_t turns = 0, received_ns = 0;
    float angle_rad = 0, continuous_rad = 0, velocity_rad_s = 0;
    bool online(int64_t now_ns) const;
};

// 设备索引仅由观察程序显式指定，不能当成稳定的实车身份。
class MotorFeedbackDecoder {
public:
    MotorFeedbackDecoder(const MotorProfile& profile, int hip_device, int wheel_device);

    bool configured() const {
        return configured_;
    }

    // 解码一帧并更新匹配电机；未知 ID 或非法格式返回 false。
    bool feed(const DmCanFrame& frame);

    const std::array<HipFeedback, 4>& hips() const {
        return hips_;
    }

    const std::array<WheelFeedback, 2>& wheels() const {
        return wheels_;
    }

    // 若上游丢帧或通信错误，连续角仅供观察，不能认定圈数准确。
    void mark_discontinuity();
    // 清空全部电机反馈和连续角历史。
    void reset();

    void reset_hips() {
        hips_ = {};
    }

    void reset_hip(unsigned index) {
        hips_[index] = {};
    }

    // 保留接收时间，下一帧有效轮反馈重新建立连续角基线。
    void reset_wheel_continuity();

private:
    MotorProfile profile_;
    int hip_device_, wheel_device_;
    bool configured_ = false;
    std::array<HipFeedback, 4> hips_{};
    std::array<WheelFeedback, 2> wheels_{};
    std::array<bool, 2> reseed_wheel_{};
};

// 本工程内的旧车标定快照，位于 src/motor_profile.cpp；不链接 H7 工程。
MotorProfile old_car_h7_profile();
}
