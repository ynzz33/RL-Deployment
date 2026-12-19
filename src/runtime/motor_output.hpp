#pragma once
#include "control/control_types.hpp"
#include <atomic>

namespace direct::control {
enum class BusRole {
    Hips,
    Wheels
};

struct MotorFrame {
    BusRole bus = BusRole::Hips;
    uint32_t id = 0;
    std::array<uint8_t, 8> data{};
};
enum class SendReason : uint8_t {
    Unknown,
    Accepted,
    Stopped,
    InputRejected,
    LatchedFault,
    DriverRejected,
    InvalidBus,
    TxBacklog
};

struct SendDetail {
    bool available = false, driver_attempted = false;
    SendReason reason = SendReason::Unknown;
};
enum class SubmissionKind : uint8_t {
    Enable,
    Torque,
    Zero,
    Disable,
    HipPoll,     // 单髋零力矩轮询，仍受发送前许可检查
    HipReenable  // 只替换当前轴原本的力矩帧
};

struct Submission {
    int64_t begin_ns = 0, end_ns = 0;
    BusRole bus = BusRole::Hips;
    uint32_t id = 0;
    SubmissionKind kind = SubmissionKind::Torque;
    bool accepted = false;
    Status status = Status::Idle;
    SendDetail detail{};
};

struct OutputRecord {
    int64_t now_ns = 0;
    TorqueCommand requested{}, applied{};
    std::array<MotorFrame, 5> frames{};
    std::array<bool, 5> accepted{};
    std::array<bool, 5> attempted{};
    unsigned zero_attempts = 0, zero_accepted = 0;
    unsigned enable_attempts = 0, enable_accepted = 0;
    unsigned disable_attempts = 0, disable_accepted = 0;
    bool dispatched = false, fault_latched = false;
    bool interrupted = false, withdrawn = false;
    // 可恢复的发送前反馈拦截也记录原因，不锁存发送器。
    Status fault_status = Status::Idle;
    // 最多记录 5 次力矩提交和 9 次撤出提交。
    std::array<Submission, 14> submissions{};
    unsigned submission_count = 0;
    bool submission_trace_truncated = false;
};

class MotorSender {
public:
    virtual ~MotorSender() = default;
    // 实现层将总线角色绑定到已核验设备；true 仅表示本地传输接受，不代表电机执行。
    virtual bool send(const MotorFrame& frame) noexcept = 0;

    // 单独使能时的零力矩轮询与正式撤出可能字节完全相同。
    virtual bool submit_frame(const MotorFrame& frame, SubmissionKind) noexcept {
        return send(frame);
    }

    // 仅运行中调用，实际发送器可在分时等待后把该髋本拍替换为恢复帧。
    virtual bool submit_active_hip(unsigned, MotorFrame& frame, SubmissionKind& kind) noexcept {
        return submit_frame(frame, kind);
    }

    // 实机发送器在归零和失能全部提交后复核故障代次。
    virtual bool confirm_withdrawal() noexcept {
        return false;
    }

    virtual Status failure_status() const noexcept {
        return Status::TransportFault;
    }

    virtual SendDetail last_send_detail() const noexcept {
        return {};
    }
};

class MotorOutput {
public:
    explicit MotorOutput(const ChassisConfig& config = {}) : config_(config) {
    }

    // 按 tick 提交电机帧；sender 执行发送，stop 可中止非零输出，返回逐次提交记录。
    OutputRecord apply(const TickResult& tick, MotorSender& sender, const std::atomic<bool>* stop = nullptr);

    // 仅在控制循环停止且故障原因解除后，清除输出侧故障锁存。
    void reset_fault() {
        fault_ = false;
        fault_status_ = Status::Idle;
    }

    bool fault_latched() const {
        return fault_;
    }

    // 将 adopted 关节力矩按 config 标定编码为四髋一轮组共 5 帧。
    static std::array<MotorFrame, 5> encode(const TorqueCommand& adopted, const ChassisConfig& config = {},
                                            PolicyProfile profile = PolicyProfile::Walk);

private:
    ChassisConfig config_;
    bool fault_ = false;
    Status fault_status_ = Status::Idle;
};
}
