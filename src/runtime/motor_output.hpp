#pragma once
#include "control/control_types.hpp"
#include <atomic>

namespace direct::control {
enum class BusRole { Hips, Wheels };
struct MotorFrame {
    BusRole bus = BusRole::Hips;
    uint32_t id = 0;
    std::array<uint8_t, 8> data{};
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
    Status fault_status = Status::Idle;
};
class MotorSender {
public:
    virtual ~MotorSender() = default;
    // The implementation binds BusRole to a verified device identity.
    // true means local transport acceptance, not remote execution.
    virtual bool send(const MotorFrame& frame) noexcept = 0;
    virtual Status failure_status() const noexcept { return Status::TransportFault; }
};
class MotorOutput {
public:
    explicit MotorOutput(const ChassisConfig& config = {}) : config_(config) {}
    OutputRecord apply(const TickResult& tick, MotorSender& sender, const std::atomic<bool>* stop = nullptr);
    void reset_fault() { fault_ = false; fault_status_ = Status::Idle; }
    bool fault_latched() const { return fault_; }
    static std::array<MotorFrame, 5> encode(const TorqueCommand& adopted, const ChassisConfig& config = {});
private:
    ChassisConfig config_;
    bool fault_ = false;
    Status fault_status_ = Status::Idle;
};
}
