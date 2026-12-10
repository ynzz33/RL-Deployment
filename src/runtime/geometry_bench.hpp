#pragma once
#include "control/geometry/leg_geometry_controller.hpp"
#include "motor_output.hpp"
#include <vector>

namespace direct::control {
class GeometryBenchIo : public MotorSender {
public:
    virtual FeedbackFrame poll() = 0;
    virtual int64_t now() const noexcept = 0;
    virtual void wait_until(int64_t) noexcept = 0;
    virtual void deadline(int64_t) noexcept = 0;
    virtual bool record(const GeometryLegResult&, Status) noexcept = 0;
    virtual bool disabled_confirmed() const noexcept = 0;
};

struct GeometryBenchResult {
    Status reason = Status::Idle;
    unsigned enables = 0, updates = 0, zeros = 0, disables = 0;
    bool confirmed = false, disabled = false;
};

// length/angle 单位 m/rad，ramp_ns/hold_ns 为过渡/保持纳秒；stop 请求撤出。
GeometryBenchResult run_geometry_bench(GeometryBenchIo&,
                                       const ChassisConfig&,
                                       float length,
                                       float angle,
                                       int64_t ramp_ns,
                                       int64_t hold_ns,
                                       const std::atomic<bool>& stop);

struct GeometryTarget {
    float length, angle;
};

// 按目标序列逐段过渡并保持，时间单位 ns；停止或故障时统一撤出。
GeometryBenchResult run_geometry_sequence(GeometryBenchIo&,
                                          const ChassisConfig&,
                                          const std::vector<GeometryTarget>&,
                                          int64_t ramp_ns,
                                          int64_t hold_ns,
                                          const std::atomic<bool>& stop);
}
