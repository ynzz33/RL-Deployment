#pragma once
#include "runtime/control_loop.hpp"
#include <cstdio>
#include <stdexcept>

namespace direct::control {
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
