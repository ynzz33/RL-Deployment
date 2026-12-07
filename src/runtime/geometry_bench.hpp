#pragma once
#include "control/geometry/leg_geometry_controller.hpp"
#include "motor_output.hpp"
#include <vector>
namespace direct::control {
class GeometryBenchIo:public MotorSender {
public:
    virtual FeedbackFrame poll()=0;
    virtual int64_t now()const noexcept=0;
    virtual void wait_until(int64_t)noexcept=0;
    virtual void deadline(int64_t)noexcept=0;
    virtual bool record(const GeometryLegResult&,Status)noexcept=0;
    virtual bool disabled_confirmed()const noexcept=0;
};
struct GeometryBenchResult {
    Status reason=Status::Idle;unsigned enables=0,updates=0,zeros=0,disables=0;
    bool confirmed=false,disabled=false;
};
GeometryBenchResult run_geometry_bench(GeometryBenchIo&,const ChassisConfig&,float length,float angle,
    int64_t ramp_ns,int64_t hold_ns,const std::atomic<bool>& stop);
struct GeometryTarget{float length,angle;};
GeometryBenchResult run_geometry_sequence(GeometryBenchIo&,const ChassisConfig&,const std::vector<GeometryTarget>&,
    int64_t ramp_ns,int64_t hold_ns,const std::atomic<bool>& stop);
}
