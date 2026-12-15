// 按机型标定解码髋/轮反馈，并维护在线与连续角状态。
#include "motor_feedback.hpp"
#include "robot_calibration.hpp"
#include <cmath>
#include <limits>
#include <algorithm>

namespace direct {
namespace {
constexpr int64_t kOfflineNs = 200000000;
constexpr int64_t kFaultConfirmNs = 100000000;
// 报文表对应 H7 的 dm.c / dji.c；H7 修改 ID 时必须同步核对。
constexpr auto kHipFeedbackIds = ChassisCalibration::hip_feedback_id;
constexpr auto kHipControlIds = ChassisCalibration::hip_control_id;
constexpr auto kWheelFeedbackIds = ChassisCalibration::wheel_feedback_id;

uint16_t be16(const uint8_t* p) {
    return uint16_t(uint16_t(p[0]) << 8 | p[1]);
}

int16_t signed16(uint16_t value) {
    return static_cast<int16_t>(value < 0x8000u ? int32_t(value) : int32_t(value) - 65536);
}

int16_t flip16(int16_t value) {
    return value == std::numeric_limits<int16_t>::min() ? value : static_cast<int16_t>(-value);
}

float mit(uint16_t raw, float range, float max_code) {
    return float(raw) * (range - (-range)) / max_code + (-range);
}

bool fresh(bool seen, int64_t received, int64_t now) {
    return seen && now >= received && now - received <= kOfflineNs;
}
}

bool HipFeedback::online(int64_t now_ns) const {
    return fresh(seen, received_ns, now_ns);
}

bool HipFeedback::fault_confirmed(int64_t now_ns) const {
    return fault_pending && status_raw >= 8 && status_raw <= 14 && now_ns >= fault_start_ns &&
           now_ns - fault_start_ns >= kFaultConfirmNs;
}

bool HipFeedback::enabled(int64_t now_ns) const {
    return online(now_ns) &&
           (status_raw == 1 || (fault_pending && !fault_confirmed(now_ns) && last_confirmed_enabled));
}

bool WheelFeedback::online(int64_t now_ns) const {
    return fresh(seen, received_ns, now_ns);
}

MotorFeedbackDecoder::MotorFeedbackDecoder(const MotorProfile& p, int hip_device, int wheel_device)
    : profile_(p), hip_device_(hip_device), wheel_device_(wheel_device),
      configured_((hip_device >= 0 || wheel_device >= 0) && hip_device >= -1 && wheel_device >= -1) {
    if (hip_device >= 0)
        for (const auto& h : p.hips)
            if (!std::isfinite(h.pos_max) || !std::isfinite(h.vel_max) || !std::isfinite(h.torque_max) ||
                !std::isfinite(h.zero) || h.pos_max <= 0 || h.vel_max <= 0 || h.torque_max <= 0 ||
                (h.sign != 1 && h.sign != -1))
                configured_ = false;
    if (wheel_device >= 0)
        for (const auto& w : p.wheels)
            if (!std::isfinite(w.gear_ratio) || w.gear_ratio <= 0 || (w.sign != 1 && w.sign != -1))
                configured_ = false;
}

void MotorFeedbackDecoder::reset() {
    hips_ = {};
    wheels_ = {};
    reseed_wheel_.fill(false);
}

void MotorFeedbackDecoder::reset_wheel_continuity() {
    reseed_wheel_.fill(true);
    for (auto& wheel : wheels_)
        wheel.continuity_valid = false;
}

void MotorFeedbackDecoder::mark_discontinuity() {
    for (auto& h : hips_)
        if (h.seen)
            h.continuity_valid = false;
    for (auto& w : wheels_)
        if (w.seen)
            w.continuity_valid = false;
}

bool MotorFeedbackDecoder::feed(const DmCanFrame& frame) {
    // 先核对格式和设备角色，再分别解码髋/轮状态并维护连续角历史。
    if (!configured_ || frame.extended || frame.remote || frame.length != 8 || frame.host_monotonic_ns < 0)
        return false;
    const auto* data = frame.data.data();
    if (frame.device_index == hip_device_)
        for (std::size_t i = 0; i < hips_.size(); ++i) {
            if (frame.id != kHipFeedbackIds[i] && frame.id != kHipControlIds[i])
                continue;
            // 控制ID兼作反馈ID时，其他主机发出的控制帧可能有相同CAN ID。
            // 额外核对反馈载荷的电机ID，避免将明显不匹配的帧认作本电机反馈。
            if ((data[0] & 15u) != kHipControlIds[i])
                return false;
            auto& h = hips_[i];
            const auto& c = profile_.hips[i];
            if (h.seen && frame.host_monotonic_ns < h.received_ns)
                return false;
            if (!h.seen)
                h.continuity_valid = true;
            else if (frame.host_monotonic_ns - h.received_ns > kOfflineNs)
                h.continuity_valid = false;
            uint16_t angle = be16(data + 1), speed = uint16_t(data[3] << 4 | data[4] >> 4),
                     torque = uint16_t((data[4] & 15u) << 8 | data[5]);
            if (c.sign < 0) {
                angle = uint16_t(65535u - angle);
                speed = uint16_t(4095u - speed);
                torque = uint16_t(4095u - torque);
            }
            if (h.seen) {
                const int delta = int(angle) - int(h.position_code);
                if (delta > 32768)
                    --h.turns;
                else if (delta < -32768)
                    ++h.turns;
            }
            const uint8_t status = data[0] >> 4;
            if (status >= 8 && status <= 14) {
                if (!h.fault_pending) {
                    h.fault_pending = true;
                    h.fault_start_ns = frame.host_monotonic_ns;
                }
            } else {
                h.fault_pending = false;
                h.last_confirmed_enabled = status == 1;
            }
            h.seen = true;
            h.received_ns = frame.host_monotonic_ns;
            h.motor_id = data[0] & 15u;
            h.status_raw = status;
            h.temp_mos = data[6];
            h.temp_rotor = data[7];
            h.position_code = angle;
            h.velocity_code = speed;
            h.torque_code = torque;
            h.position_rad = mit(angle, c.pos_max, 65535.0f);
            h.zeroed_rad = h.position_rad + c.zero;
            h.continuous_rad = h.zeroed_rad + float(h.turns) * (2.0f * c.pos_max);
            h.velocity_rad_s = mit(speed, c.vel_max, 4095.0f);
            h.torque_nm = mit(torque, c.torque_max, 4095.0f);
            h.received_can_id = frame.id;
            h.source_timestamp_raw = frame.sdk_timestamp_raw;
            std::copy_n(data, 8, h.received_payload.begin());
            return true;
        }
    if (frame.device_index == wheel_device_)
        for (std::size_t i = 0; i < wheels_.size(); ++i) {
            if (frame.id != kWheelFeedbackIds[i])
                continue;
            auto& w = wheels_[i];
            const auto& c = profile_.wheels[i];
            if (w.seen && frame.host_monotonic_ns < w.received_ns)
                return false;
            if (be16(data) >= 8192u)
                return false;
            if (reseed_wheel_[i]) {
                w = {};
                reseed_wheel_[i] = false;
            }
            if (!w.seen)
                w.continuity_valid = true;
            else if (frame.host_monotonic_ns - w.received_ns > kOfflineNs)
                w.continuity_valid = false;
            uint16_t angle = be16(data);
            int16_t speed = signed16(be16(data + 2)), current = signed16(be16(data + 4));
            if (c.sign < 0) {
                if (angle != 0)
                    angle = uint16_t(8192u - angle);
                speed = flip16(speed);
                current = flip16(current);
            }
            if (w.seen) {
                const int delta = int(angle) - int(w.encoder_code);
                if (delta > 4096)
                    --w.turns;
                else if (delta < -4096)
                    ++w.turns;
            }
            w.seen = true;
            w.received_ns = frame.host_monotonic_ns;
            w.encoder_code = angle;
            w.speed_rpm = speed;
            w.current_raw = current;
            w.temperature = static_cast<int8_t>(data[6]);
            w.angle_rad = float(angle) * (0.0007669903939f / c.gear_ratio);
            w.continuous_rad = float(w.turns * 8192 + angle) * (0.0007669903939f / c.gear_ratio);
            w.velocity_rad_s = float(speed) * (0.1047197551f / c.gear_ratio);
            w.hardware_encoder = be16(data);
            w.hardware_rpm = signed16(be16(data + 2));
            w.hardware_current_raw = signed16(be16(data + 4));
            w.received_can_id = frame.id;
            w.source_timestamp_raw = frame.sdk_timestamp_raw;
            std::copy_n(data, 8, w.received_payload.begin());
            return true;
        }
    return false;
}
}
