#pragma once
#include "control/process/board_controller.hpp"
#include "motor_output.hpp"
#include <atomic>
#include "lqr_bench_program.hpp"
namespace direct::control {
class LqrBenchIo:public MotorSender {
public:
    virtual FeedbackFrame poll()=0;
    virtual int64_t now()const noexcept=0;
    virtual void wait_until(int64_t)noexcept=0;
    virtual void deadline(int64_t)noexcept=0;
    virtual bool record(const FeedbackFrame&,const TickResult&,const OutputRecord&)noexcept=0;
    virtual bool disabled_confirmed()const noexcept=0;
};
struct LqrBenchResult {
    Status reason=Status::Idle;unsigned enables=0,updates=0,zeros=0,disables=0;
    unsigned valid_updates=0,normal_updates=0;
    unsigned late_cycles=0;int64_t maximum_lateness_ns=0,maximum_cycle_ns=0;
    bool deadline_guard_triggered=false;
    bool confirmed=false,disabled=false;
};
// No RC freshness claim. The CLI's one-shot lease is the operator authority;
// all real device timeouts, final output guards and fault withdrawal remain.
Status lqr_bench_health(const FeedbackFrame&,const ChassisConfig&,int64_t now,bool include_dm);
LqrBenchResult run_lqr_bench(LqrBenchIo&,const ChassisConfig&,float length,int64_t duration_ns,const std::atomic<bool>&,const LqrBenchProgramConfig*program=nullptr);
}
