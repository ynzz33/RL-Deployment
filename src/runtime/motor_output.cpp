// 将关节力矩编码为电机帧，并统一处理发送失败和安全撤出。
#include "motor_output.hpp"
#include "control/math.hpp"
#include <algorithm>
#include <cmath>
#include <chrono>

namespace direct::control {
namespace {
constexpr auto hip_ids = ChassisCalibration::hip_control_id;
constexpr std::array<unsigned, 2> wheel_slots{1, 0}; // 左轮 0x202，右轮 0x201。
constexpr float hip_limit = ChassisCalibration::hip_torque_max;

uint16_t torque_code(float value) {
    const float bounded = clip(value, hip_limit);
    return static_cast<uint16_t>((bounded + hip_limit) / (2.0f * hip_limit) * 4095.0f);
}

bool finite_command(const TorqueCommand& torque) {
    return finite(torque.hips) && finite(torque.wheels);
}
}

std::array<MotorFrame, 5> MotorOutput::encode(const TorqueCommand& adopted, const ChassisConfig& config) {
    TorqueCommand value{};
    if (adopted.valid && finite_command(adopted))
        value = adopted;
    std::array<MotorFrame, 5> frames{};
    for (unsigned i = 0; i < 4; ++i) {
        auto& frame = frames[i];
        frame.bus = BusRole::Hips;
        frame.id = hip_ids[i];
        const auto code = torque_code(value.hips[i] * float(config.hip_output_sign[i]));
        // 沿用纯力矩 MIT 编码：p=4095、v=4095、kp=kd=0。
        frame.data = {0x0f, 0xff, 0xff, 0xf0, 0, 0, uint8_t(code >> 8), uint8_t(code)};
    }
    auto& wheels = frames[4];
    wheels.bus = BusRole::Wheels;
    wheels.id = 0x200;
    const float per_raw = (0.30f * 20.0f) / 16384.0f * (config.wheel_reduction / 19.2f);
    for (unsigned i = 0; i < 2; ++i) {
        const float torque = clip(value.wheels[i], config.wheel_torque_limit);
        const float signed_torque = torque * float(config.wheel_output_sign[i]);
        const int raw = static_cast<int>(clip(signed_torque / per_raw, 16384.0f));
        const auto code = static_cast<uint16_t>(static_cast<int16_t>(raw));
        wheels.data[wheel_slots[i] * 2] = uint8_t(code >> 8);
        wheels.data[wheel_slots[i] * 2 + 1] = uint8_t(code);
    }
    return frames;
}

OutputRecord MotorOutput::apply(const TickResult& tick, MotorSender& sender, const std::atomic<bool>* stop) {
    // 1. 建立本拍记录及发送、故障和撤出操作。
    OutputRecord record{};
    Status feedback_rejection = Status::Idle;
    record.now_ns = tick.now_ns;
    record.requested = tick.candidate;
    const auto submit = [&](const MotorFrame& frame, SubmissionKind kind) {
        Submission item{};
        item.bus = frame.bus;
        item.id = frame.id;
        item.kind = kind;
        item.begin_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now().time_since_epoch())
                            .count();
        item.accepted = sender.submit_frame(frame, kind);
        item.end_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::steady_clock::now().time_since_epoch())
                          .count();
        item.detail = sender.last_send_detail();
        item.status = item.accepted ? Status::Running : sender.failure_status();
        if (record.submission_count < record.submissions.size())
            record.submissions[record.submission_count++] = item;
        else
            record.submission_trace_truncated = true;
        return item.accepted;
    };
    const auto failed = [&](bool withdrawing = false) {
        const auto status = sender.failure_status();
        const auto detail = sender.last_send_detail();
        // IMU 保护在调用驱动以前拒绝本帧；撤出仍走常规的失败锁存。
        if (!withdrawing && status == Status::ImuTimeout && detail.available && !detail.driver_attempted &&
            detail.reason == SendReason::InputRejected) {
            feedback_rejection = status;
            return;
        }
        if (!fault_)
            fault_status_ = status;
        fault_ = true;
    };
    const auto stopped = [&] {
        return stop && stop->load(std::memory_order_acquire);
    };
    const auto state_command = [](unsigned hip, uint8_t code) {
        MotorFrame frame{};
        frame.id = hip_ids[hip];
        frame.data.fill(0xff);
        frame.data[7] = code;
        return frame;
    };
    const auto withdraw = [&] {
        record.withdrawn = true;
        const auto zero = encode({}, config_);
        for (const auto& frame : zero) {
            ++record.zero_attempts;
            if (submit(frame, SubmissionKind::Zero))
                ++record.zero_accepted;
            else
                failed(true);
        }
        for (unsigned i = 0; i < 4; ++i) {
            ++record.disable_attempts;
            if (submit(state_command(i, 0xfd), SubmissionKind::Disable))
                ++record.disable_accepted;
            else
                failed(true);
        }
    };
    // 2. 按停止、故障和失能请求决定是否立即撤出。
    record.interrupted = stopped();
    record.dispatched =
        tick.dispatch || tick.enable_requested || tick.disable_requested || record.interrupted;
    if (!record.dispatched) {
        record.fault_latched = fault_;
        record.fault_status = fault_status_;
        return record;
    }
    if (fault_ || record.interrupted || tick.disable_requested) {
        withdraw();
        if (tick.disable_requested && !record.interrupted && !stopped() &&
            record.zero_accepted == 5 && record.disable_accepted == 4 && sender.confirm_withdrawal())
            reset_fault();
        record.fault_latched = fault_;
        record.fault_status = fault_status_;
        return record;
    }
    // 3. 单独处理使能请求，逐帧检查停止与提交结果。
    if (tick.enable_requested) {
        for (unsigned i = 0; i < 4; ++i) {
            if (stopped()) {
                record.interrupted = true;
                break;
            }
            ++record.enable_attempts;
            if (submit(state_command(i, 0xfc), SubmissionKind::Enable))
                ++record.enable_accepted;
            else {
                failed();
                break;
            }
        }
        if (fault_ || record.interrupted || feedback_rejection != Status::Idle)
            withdraw();
        record.fault_latched = fault_;
        record.fault_status = fault_ ? fault_status_ : feedback_rejection;
        return record;
    }
    // 4. 校验并限制候选力矩，编码发送；中途失败时统一归零、失能。
    if (tick.permit && tick.candidate.valid && finite_command(tick.candidate) && !fault_ &&
        !record.interrupted) {
        record.applied = tick.candidate;
        for (float& v : record.applied.hips)
            v = clip(v, hip_limit);
        for (float& v : record.applied.wheels)
            v = clip(v, config_.wheel_torque_limit);
    }
    record.frames = encode(record.applied, config_);
    for (unsigned i = 0; i < record.frames.size(); ++i) {
        if (stopped()) {
            record.interrupted = true;
            break;
        }
        record.attempted[i] = true;
        record.accepted[i] = submit(record.frames[i], SubmissionKind::Torque);
        if (!record.accepted[i]) {
            failed();
            break;
        }
    }
    if (fault_ || record.interrupted || feedback_rejection != Status::Idle) {
        withdraw();
    }
    record.fault_latched = fault_;
    record.fault_status = fault_ ? fault_status_ : feedback_rejection;
    return record;
}
}
