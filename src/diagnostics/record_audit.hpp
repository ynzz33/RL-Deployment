#pragma once
#include "runtime/control_loop.hpp"
#include <cstdio>
#include <stdexcept>

namespace direct::control {
inline constexpr const char* process_audit_columns =
    ",generation,tick,rc_s1,rc_s2,rc_wheel,rc_ch0,rc_ch1,rc_ch2,rc_ch3,operator_enabled,prearm_only,"
    "output_permitted,lqr_action,cmd_v,cmd_yaw_rate,cmd_length,measured_length_l,measured_length_r,"
    "stair_flags,stair_events,stair_deviation_l,stair_deviation_r,stair_accel_l,stair_accel_r,"
    "applied_valid,applied_h0,applied_h1,applied_h2,applied_h3,applied_w0,applied_w1";

// 原遥控帧、消抖后动作与提交结果并列记录，不能把候选指令当成已执行力矩。
inline void write_process_audit(std::FILE* file, const ControlRecord& r) {
    const auto& f = r.feedback;
    const auto& t = r.control;
    const auto& c = t.command;
    const auto& p = t.process;
    const auto& a = r.output.applied;
    if (std::fprintf(file, ",%llu,%llu,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,"
                           "%u,%u,%.9g,%.9g,%.9g,%.9g,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g",
                     static_cast<unsigned long long>(t.generation), static_cast<unsigned long long>(t.tick),
                     int(f.remote_s1), int(f.remote_s2), int(f.remote_wheel), int(f.remote_channels[0]),
                     int(f.remote_channels[1]), int(f.remote_channels[2]), int(f.remote_channels[3]),
                     unsigned(c.operator_enabled), unsigned(c.prearm_only), unsigned(c.output_permitted),
                     unsigned(c.lqr_action), c.velocity, c.yaw_rate, c.leg_length,
                     p.measured_length[0], p.measured_length[1], unsigned(p.stair_flags), unsigned(p.stair_events),
                     p.stair_deviation[0], p.stair_deviation[1], p.stair_acceleration[0], p.stair_acceleration[1],
                     unsigned(a.valid), a.hips[0], a.hips[1], a.hips[2], a.hips[3], a.wheels[0], a.wheels[1]) < 0)
        throw std::runtime_error("process audit write failed");
}

inline constexpr const char* record_audit_columns =
    ",imu_sensor_counter_fault,imu_duplicate_packets,imu_counter_backwards,imu_counter_wraps,log_sequence,log_dropped_before,timing_valid,input_begin_ns,input_end_ns,compute_begin_ns,compute_end_ns,output_begin_ns,output_end_ns,log_enqueue_begin_ns,log_enqueued_ns,log_dequeued_ns,submission_count,submission_trace_truncated,submission_trace";

// 提交追踪以分号分隔记录、竖线分隔数值字段；字段顺序见会话清单，不改变 CAN 报文。
inline void write_record_audit(std::FILE* file, const ControlRecord& r) {
    // 将本拍逐次提交及分阶段时序追加到日志列，不改变报文内容。
    const auto& f = r.feedback;
    const auto& t = r.timing;
    const auto& o = r.output;
    if (std::fprintf(file,
                     ",%u,%llu,%llu,%llu,%llu,%llu,%u",
                     unsigned(f.imu_sensor_counter_fault),
                     static_cast<unsigned long long>(f.imu_duplicate_packets),
                     static_cast<unsigned long long>(f.imu_counter_backwards),
                     static_cast<unsigned long long>(f.imu_counter_wraps),
                     static_cast<unsigned long long>(r.log_sequence),
                     static_cast<unsigned long long>(r.log_dropped_before),
                     unsigned(t.valid)) < 0)
        throw std::runtime_error("audit counters write failed");
    for (int64_t stamp : {t.input_begin_ns,
                          t.input_end_ns,
                          t.compute_begin_ns,
                          t.compute_end_ns,
                          t.output_begin_ns,
                          t.output_end_ns,
                          t.enqueue_begin_ns,
                          t.enqueued_ns,
                          t.dequeued_ns})
        if (std::fprintf(file, ",%lld", static_cast<long long>(stamp)) < 0)
            throw std::runtime_error("audit timestamp write failed");
    if (std::fprintf(file, ",%u,%u,", o.submission_count, unsigned(o.submission_trace_truncated)) < 0)
        throw std::runtime_error("audit submission count write failed");
    for (unsigned i = 0; i < o.submission_count; ++i) {
        const auto& s = o.submissions[i];
        if (std::fprintf(file,
                         "%s%u|%u|%u|%u|%u|%u|%u|%d|%lld|%lld",
                         i ? ";" : "",
                         unsigned(s.bus),
                         s.id,
                         unsigned(s.kind),
                         unsigned(s.accepted),
                         unsigned(s.detail.available),
                         unsigned(s.detail.driver_attempted),
                         unsigned(s.detail.reason),
                         int(s.status),
                         static_cast<long long>(s.begin_ns),
                         static_cast<long long>(s.end_ns)) < 0)
            throw std::runtime_error("audit submission write failed");
    }
}
}
