#pragma once
#include "runtime/control_loop.hpp"
#include "control/rl/down_ramp.hpp"
#include <cstdio>

namespace direct::control {
// 后台复核输出和日志完整性，不回写控制状态。
class DownObserver : public DownDetector {
public:
    static constexpr const char* header =
        "now_ns,log_sequence,reset_count,selected,phase,event,policy_tick,vx_cmd,wheel_proxy_m_s,"
        "FN_left,FN_right,vertical_accel_m_s2,pitch_rad,roll_rad,yaw_rate_rad_s,mid_travel_proxy_m,"
        "stable_ticks,soft_ticks,ground_truth_valid,walk_switch_executed,"
        "operator_vx_unclipped,cmd_leg_length_m,cmd_model_height_m,target_ready,"
        "down_ramp_active,down_ramp_cap_m_s,requested_profile,adopted_pd_profile\n";

    const char* update(const ControlRecord& r) {
        const bool output_ok = !r.output.interrupted && !r.output.fault_latched &&
                               r.output.fault_status == Status::Idle;
        return step(r.control, r.feedback, r.log_sequence, output_ok);
    }

    void record(FILE* file, const ControlRecord& r) {
        const auto& t = r.control;
        if (!running_ && !t.command.down_observe)
            return;
        const char* event = update(r);
        const auto& p = t.process;
        std::fprintf(file,
                     "%lld,%llu,%llu,%u,%s,%s,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%u,%u,0,0,"
                     "%.9g,%.9g,%.9g,%u,%u,%.9g,%d,%d\n",
                     (long long)t.now_ns,
                     (unsigned long long)r.log_sequence,
                     (unsigned long long)t.generation,
                     unsigned(t.command.down_observe),
                     name(),
                     event,
                     unsigned(t.policy_requested),
                     t.command.velocity,
                     speed(r.feedback),
                     p.support_force[0],
                     p.support_force[1],
                     p.vertical_accel,
                     p.body_pitch,
                     p.body_roll,
                     p.yaw_rate,
                     travel_,
                     stable_,
                     soft_,
                     t.command.operator_vx_unclipped,
                     t.command.leg_length,
                     t.command.down_height_command,
                     unsigned(t.command.down_target_ready),
                     unsigned(t.down_ramp_active),
                     t.down_ramp_cap,
                     t.policy_requested ? int(t.policy.profile) : -1,
                     t.capture.pd_tick && t.capture.applied_valid ? int(t.capture.applied.input.profile) : -1);
    }

};
}
