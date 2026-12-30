#pragma once
#include "runtime/control_loop.hpp"
#include "diagnostics/down_observer.hpp"
#include <algorithm>
#include <cstdio>
#include <chrono>
#include <string>
#include <stdexcept>
#include <limits>
#ifdef __linux__
#include <unistd.h>
#endif

namespace direct::control {
// 只由现有日志线程写入；PD拍与策略事件分别记录，沿用同一Jetson单调时钟。
class RlCaptureLog {
public:
    explicit RlCaptureLog(const std::string& control_path, bool observe_down = false) {
        if (observe_down)
            down_ = std::fopen((control_path + ".down.csv").c_str(), "wx");
        pd_ = std::fopen((control_path + ".capture.csv").c_str(), "wx");
        policy_ = std::fopen((control_path + ".policy.csv").c_str(), "wx");
        raw_can_ = std::fopen((control_path + ".raw_can.csv").c_str(), "wx");
        if (!pd_ || !policy_ || !raw_can_ || (observe_down && !down_)) {
            close();
            throw std::runtime_error("Cannot exclusively create RL capture files");
        }
        if (down_)
            std::fputs(DownObserver::header, down_);
        std::fputs(
            "now_ns,tick,reset_count,log_sequence,log_dropped_before,mode,status,permit,dispatch,fault,output_fault,transport_fault,imu_valid,remote_valid,remote_rx_ns,rc_s1,rc_s2,rc_wheel",
            pd_);
        for (unsigned i = 0; i < 4; ++i)
            std::fprintf(pd_, ",rc_ch%u", i);
        std::fputs(
            ",cmd_vx_before_model_clip,cmd_yaw_before_model_clip,cmd_leg_length_m,model_vx,model_yaw,model_height_m,model_height_valid,source_operator,spin,jump_requested,jump_standby,requested_seq,returned_seq,adopted_seq,applied_valid,profile,request_ns,queued_ns,inference_begin_ns,inference_end_ns,result_received_ns,accepted_ns,pd_begin_ns,pd_end_ns,rejected_results,saturated,imu_rx_ns,imu_sensor_ms",
            pd_);
        for (const char* key : {"quat_w",
                                "quat_x",
                                "quat_y",
                                "quat_z",
                                "raw_roll_deg",
                                "raw_pitch_deg",
                                "raw_yaw_deg",
                                "raw_gx_deg_s",
                                "raw_gy_deg_s",
                                "raw_gz_deg_s",
                                "raw_ax_g",
                                "raw_ay_g",
                                "raw_az_g",
                                "body_gx_rad_s",
                                "body_gy_rad_s",
                                "body_gz_rad_s",
                                "body_ax_m_s2",
                                "body_ay_m_s2",
                                "body_az_m_s2"})
            std::fprintf(pd_, ",%s", key);
        std::fputs(
            ",measured_leg_l_m,measured_leg_r_m,measured_angle_l_rad,measured_angle_r_rad,geometry_height_m,geometry_height_valid,bus_voltage_v,bus_voltage_valid,sync_edge_ns,sync_edge_valid",
            pd_);
        for (const char* axis : {"lf", "lr", "rf", "rr", "lw", "rw"}) {
            for (const char* key : {"position",
                                    "velocity",
                                    "feedback_nm",
                                    "current_physical_raw",
                                    "current_hardware_raw",
                                    "hardware_rpm",
                                    "hardware_encoder",
                                    "temperature",
                                    "rotor_temperature",
                                    "status_raw",
                                    "valid",
                                    "fb_rx_ns",
                                    "source_timestamp_raw",
                                    "source_timestamp_valid",
                                    "fb_can_id",
                                    "fb_payload",
                                    "target_unclipped",
                                    "target",
                                    "torque_unclipped",
                                    "torque_clipped",
                                    "request_physical_nm",
                                    "applied_physical_nm",
                                    "command_can_id",
                                    "command_code",
                                    "submit_begin_ns",
                                    "submit_end_ns",
                                    "submit_accepted",
                                    "submit_kind"})
                std::fprintf(pd_, ",%s_%s", key, axis);
        }
        array_header(pd_, "obs", 25);
        array_header(pd_, "history", 125);
        array_header(pd_, "actions_raw", 6);
        array_header(pd_, "actions_used", 6);
        array_header(pd_, "previous_action_cache", 6);
        array_header(pd_, "pd_position", 4);
        array_header(pd_, "pd_velocity", 6);
        std::fputs(
            ",height_capture_active,height_stage,height_stage_target_m,height_ramp_command_m,height_transitioning,height_transition_begin_ns,height_transition_end_ns,height_hold_ns,height_hold_ready,height_edge_ready,height_advances,operator_vx_unclipped,operator_yaw_unclipped,raw_can_batch_count,raw_can_batch_overflow,height_pd_hold_ns,height_pd_hold_ready,down_ramp_active,down_ramp_cap_m_s",
            pd_);
        std::fputs(",step_selected,step_cmd_height_m,step_handback,step_wait_center,step_requested_profile", pd_);
        std::fputs(",step_switch_up,step_phase,step_completed,step_rearmed,step_support_ticks,step_rise_est_m,step_travel_est_m", pd_);
        std::fputs(",jump_crouching,step_ready,step_auto,step_aborted,step_zero_hold", pd_);
        std::fputs(",step_standby,step_visual_trigger,step_depth_frame,step_depth_capture_ns,step_valid_pixels,"
                   "step_depth_hits,step_depth_match,step_confirmed_frames,step_second_score,step_levels,step_recoveries,"
                   "step_wait_ms,step_calm_ms,step_return_reason", pd_);
        std::fputc('\n', pd_);
        std::fputs(
            "control_ns,log_sequence,log_dropped_before,batch_overflow,rx_ns,source_timestamp_raw,device_index,channel,can_id,length,fd,brs,extended,remote,esi,direction_raw,ack_raw,payload_hex\n",
            raw_can_);
        std::fputs(
            "event,now_ns,tick,reset_count,log_sequence,log_dropped_before,sequence,input_reset,profile,valid,accepted,request_ns,queued_ns,inference_begin_ns,inference_end_ns,result_received_ns,rejected_results",
            policy_);
        array_header(policy_, "obs", 25);
        array_header(policy_, "history", 125);
        array_header(policy_, "actions", 6);
        array_header(policy_, "walk_memory", 139);
        std::fputs(",recurrent_walk,step_frame,step_capture_ns,step_depth_masked,"
                   "step_slow_wheel_rad_s,step_filtered_m_s,step_impact_ticks,step_trace_valid", policy_);
        std::fputc('\n', policy_);
        FILE* meta = std::fopen((control_path + ".capture.meta.json").c_str(), "wx");
        if (!meta) {
            close();
            throw std::runtime_error("Cannot create capture metadata");
        }
        const char* description =
            "{\"schema\":\"jetson-direct-rl-capture-v3\",\"time\":\"Jetson steady_clock nanoseconds\",\"float_format\":\"9 significant digits for FP32 roundtrip\",\"pd_file\":\"control.csv.capture.csv\",\"policy_file\":\"control.csv.policy.csv\",\"raw_can_file\":\"control.csv.raw_can.csv\",\"raw_can_scope\":\"Every CAN receive event consumed by live_input; 64 events per control read; overflow explicitly recorded and causes recorder failure; upstream receiver losses counted separately. Not an independent bus sniffer.\",\"policy_link\":\"input_reset+sequence; adopted snapshot used for PD\",\"wheel_feedback_sign\":\"hardware_raw untouched; physical_raw left -1 right +1; model signs left +1 right -1\",\"source_timestamp\":\"opaque upstream raw value, no claimed units; valid=0 when absent\",\"bus_voltage_available\":false,\"sync_LED_available\":false,\"independent_ground_velocity_available\":false,\"absolute_C620_torque_calibration_available\":false,\"geometry\":\"current observe snapshot; hip-wheel projection not absolute ground height\",\"height_capture\":\"--static-height-capture only: normal RL left-up/right-mid; left stick ch3 >=330 advances once after abs(ch3)<=100; stages model heights 0.18648,0.20,0.22,0.24,0.26m; 3s linear ramp; vx/yaw zero; hold_ready after 22s; final stage holds; early user advances remain allowed and recorded\",\"pd_hold\":\"height_pd_hold_ns counts continuously permitted PD with adopted model height at stage target; separate from command hold time\"}\n";
        // 保留原元数据说明并另存本版扩展，避免将最新帧快照误认作全部接收流。
        const bool meta_failed = std::fputs(description, meta) < 0;
        const int meta_close = std::fclose(meta);
        if (meta_failed || meta_close) {
            close();
            throw std::runtime_error("Capture metadata write failed");
        }
        flush(false);
    }

    ~RlCaptureLog() {
        close();
    }

    RlCaptureLog(const RlCaptureLog&) = delete;
    RlCaptureLog& operator=(const RlCaptureLog&) = delete;

    void write(const ControlRecord& r) {
        if (down_)
            down_observer_.record(down_, r);
        raw_can_rows(r);
        if (r.control.policy_requested)
            policy_row("request", r, r.control.policy, {}, false, false, 0, 0);
        if (r.control.capture.result_event) {
            const auto& c = r.control.capture;
            policy_row("return",
                       r,
                       c.returned.input,
                       c.returned.action,
                       c.returned.valid,
                       c.result_accepted,
                       c.returned.inference_begin_ns,
                       c.returned.inference_end_ns);
        }
        if (r.control.capture.pd_tick)
            pd_row(r);
        if (std::chrono::steady_clock::now() - last_flush_ >= std::chrono::seconds(1))
            flush(true);
        if (std::ferror(pd_) || std::ferror(policy_) || std::ferror(raw_can_) || (down_ && std::ferror(down_)))
            throw std::runtime_error("RL capture write failure");
    }

    void pause() { flush(true); }

    void finish() {
        flush(true);
        const int a = std::fclose(pd_);
        pd_ = nullptr;
        const int b = std::fclose(policy_);
        policy_ = nullptr;
        const int c = std::fclose(raw_can_);
        raw_can_ = nullptr;
        const int d = down_ ? std::fclose(down_) : 0;
        down_ = nullptr;
        if (a || b || c || d)
            throw std::runtime_error("RL capture close failure");
    }

private:
    DownObserver down_observer_;
    FILE* down_ = nullptr;
    FILE* pd_ = nullptr;
    FILE* policy_ = nullptr;
    FILE* raw_can_ = nullptr;
    std::chrono::steady_clock::time_point last_flush_ = std::chrono::steady_clock::now();

    static void array_header(FILE* f, const char* name, unsigned n) {
        for (unsigned i = 0; i < n; ++i)
            std::fprintf(f, ",%s_%u", name, i);
    }

    template <class T> static void array(FILE* f, const T& x) {
        for (auto value : x)
            std::fprintf(f, ",%.9g", double(value));
    }

    template <class T> static void hex(FILE* f, const T& x) {
        for (auto value : x)
            std::fprintf(f, "%02x", unsigned(value));
    }

    void close() noexcept {
        if (pd_)
            std::fclose(pd_);
        if (policy_)
            std::fclose(policy_);
        if (raw_can_)
            std::fclose(raw_can_);
        if (down_)
            std::fclose(down_);
        pd_ = policy_ = raw_can_ = down_ = nullptr;
    }

    void flush(bool durable) {
        if (std::fflush(pd_) || std::fflush(policy_) || std::fflush(raw_can_) || (down_ && std::fflush(down_)))
            throw std::runtime_error("RL capture flush failure");
#ifdef __linux__
        if (durable &&
            (::fdatasync(::fileno(pd_)) || ::fdatasync(::fileno(policy_)) || ::fdatasync(::fileno(raw_can_)) ||
             (down_ && ::fdatasync(::fileno(down_)))))
            throw std::runtime_error("RL capture durable flush failure");
#else
        (void)durable;
#endif
        last_flush_ = std::chrono::steady_clock::now();
    }

    void policy_row(const char* event,
                    const ControlRecord& r,
                    const PolicyInput& input,
                    const std::array<float, 6>& actions,
                    bool valid,
                    bool accepted,
                    int64_t begin,
                    int64_t end) {
        const auto& t = r.control;
        const auto& c = t.capture;
        std::fprintf(policy_,
                     "%s,%lld,%llu,%llu,%llu,%llu,%llu,%llu,%d,%u,%u,%lld,%lld,%lld,%lld,%lld,%llu",
                     event,
                     (long long)t.now_ns,
                     (unsigned long long)t.tick,
                     (unsigned long long)t.generation,
                     (unsigned long long)r.log_sequence,
                     (unsigned long long)r.log_dropped_before,
                     (unsigned long long)input.sequence,
                     (unsigned long long)input.generation,
                     int(input.profile),
                     unsigned(valid),
                     unsigned(accepted),
                     (long long)input.requested_ns,
                     (long long)input.queued_ns,
                     (long long)begin,
                     (long long)end,
                     (long long)c.result_received_ns,
                     (unsigned long long)c.rejected_results);
        const auto& trace = c.returned.step_trace;
        const bool traced = end && valid && input.profile == PolicyProfile::Step && trace.capture_ns > 0;
        auto obs = input.observation;
        if (traced)
            std::copy(trace.previous.begin(), trace.previous.end(), obs.begin() + 19);
        array(policy_, obs);
        array(policy_, input.history);
        array(policy_, actions);
        // request 记录 memory_in，return 记录候选 memory_out，是否采用看 accepted。
        const auto& memory = end ? c.returned.walk_next : input.walk_memory;
        if (memory)
            array(policy_, *memory);
        else {
            static const std::string empty(139, ',');
            std::fputs(empty.c_str(), policy_);
        }
        std::fprintf(policy_, ",%u", unsigned(memory.has_value()));
        if (traced) {
            std::fprintf(policy_, ",%llu,%lld,%u", (unsigned long long)trace.frame,
                         (long long)trace.capture_ns, unsigned(input.mask_step_depth));
            array(policy_, trace.impact);
            std::fputs(",1", policy_);
        } else {
            std::fputs(",,,,,,,0", policy_);
        }
        std::fputc('\n', policy_);
    }

    void pd_row(const ControlRecord& r) {
        const auto& t = r.control;
        const auto& c = t.capture;
        const auto& f = r.feedback;
        const auto& o = r.output;
        const auto& input = c.applied.input;
        const float model_height = c.applied_valid ? input.observation[8] / 5.0f : 0;
        const float vx_scale = input.profile == PolicyProfile::Jump ? 3.0f : 2.0f;
        std::fprintf(pd_,
                     "%lld,%llu,%llu,%llu,%llu,%d,%d,%u,%u,%u,%u,%u,%u,%u,%lld,%d,%d,%d",
                     (long long)t.now_ns,
                     (unsigned long long)t.tick,
                     (unsigned long long)t.generation,
                     (unsigned long long)r.log_sequence,
                     (unsigned long long)r.log_dropped_before,
                     int(t.mode),
                     int(t.status),
                     unsigned(t.permit),
                     unsigned(t.dispatch),
                     unsigned(t.fault_latched),
                     unsigned(o.fault_latched),
                     unsigned(f.transport_fault),
                     unsigned(f.imu_valid),
                     unsigned(f.remote_valid),
                     (long long)f.remote_received_ns,
                     f.remote_s1,
                     f.remote_s2,
                     f.remote_wheel);
        for (auto v : f.remote_channels)
            std::fprintf(pd_, ",%d", v);
        std::fprintf(
            pd_,
            ",%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%u,1,%u,%u,%u,%llu,%llu,%llu,%u,%d,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%llu,%u,%lld,%u",
            t.command.velocity,
            t.command.yaw_rate,
            t.command.leg_length,
            c.applied_valid ? input.observation[6] / vx_scale : 0,
            c.applied_valid ? input.observation[7] / .25f : 0,
            model_height,
            unsigned(c.applied_valid),
            unsigned(t.command.spin),
            unsigned(t.command.jump),
            unsigned(t.command.jump_policy_standby),
            (unsigned long long)c.latest_requested_sequence,
            (unsigned long long)c.returned.input.sequence,
            (unsigned long long)input.sequence,
            unsigned(c.applied_valid),
            int(input.profile),
            (long long)input.requested_ns,
            (long long)input.queued_ns,
            (long long)c.applied.inference_begin_ns,
            (long long)c.applied.inference_end_ns,
            (long long)c.accepted_ns,
            (long long)c.accepted_ns,
            (long long)c.pd_begin_ns,
            (long long)c.pd_end_ns,
            (unsigned long long)c.rejected_results,
            unsigned(saturated(c)),
            (long long)f.imu_received_ns,
            f.imu.sensor_ms);
        array(pd_, f.imu.quaternion);
        array(pd_, f.imu.euler_deg);
        array(pd_, f.imu.gyro_deg_s);
        array(pd_, f.imu.acc_g);
        array(pd_, c.body_gyro);
        for (float v : c.body_acc_g)
            std::fprintf(pd_, ",%.9g", v * 9.81f);
        array(pd_, t.process.measured_length);
        array(pd_, t.process.measured_angle);
        std::fprintf(
            pd_, ",%.9g,%u,nan,0,0,0", t.process.geometry_height, unsigned(t.process.geometry_height_valid));
        for (unsigned i = 0; i < 6; ++i) {
            const bool hip = i < 4;
            const unsigned j = hip ? i : i - 4;
            const Submission* submit = nullptr;
            for (unsigned n = 0; n < o.submission_count; ++n) {
                const auto& s = o.submissions[n];
                if ((hip && s.bus == BusRole::Hips && s.id == ChassisCalibration::hip_control_id[j]) ||
                    (!hip && s.bus == BusRole::Wheels))
                    submit = &s;
            }
            const auto& cmd = o.frames[hip ? j : 4];
            const unsigned slot = j == 0 ? 1 : 0;
            // 单髋使能帧不携带力矩码，不能把 0xfffc 误读为大力矩。
            const int code = hip && submit && submit->kind == SubmissionKind::HipReenable ? -1 :
                             hip ? int((unsigned(cmd.data[6] & 15) << 8) | cmd.data[7])
                                 : int(int16_t((unsigned(cmd.data[slot * 2]) << 8) | cmd.data[slot * 2 + 1]));
            std::fprintf(pd_,
                         ",%.9g,%.9g,%.9g,%d,%d,%d,%u,%d,%u,%u,%u,%lld,%llu,%u,%u,",
                         hip ? f.hip_position[j] : f.wheel_position[j],
                         hip ? f.hip_velocity[j] : f.wheel_velocity[j],
                         hip ? f.hip_torque[j] : std::numeric_limits<float>::quiet_NaN(),
                         hip ? 0 : int(f.wheel_current_raw[j]),
                         hip ? 0 : int(f.wheel_hardware_current_raw[j]),
                         hip ? 0 : int(f.wheel_hardware_rpm[j]),
                         hip ? 0 : unsigned(f.wheel_hardware_encoder[j]),
                         hip ? int(f.hip_mos_temperature[j]) : int(f.wheel_temperature[j]),
                         hip ? unsigned(f.hip_rotor_temperature[j]) : 0,
                         hip ? unsigned(f.hip_status[j]) : 0,
                         unsigned(f.feedback_valid[i] && f.motor_received_ns[i] > 0 &&
                                  f.now_ns >= f.motor_received_ns[i] &&
                                  f.now_ns - f.motor_received_ns[i] <= ChassisConfig::feedback_timeout_ns),
                         (long long)f.motor_received_ns[i],
                         (unsigned long long)f.feedback_source_timestamp_raw[i],
                         unsigned(f.feedback_source_timestamp_raw[i] != 0),
                         f.feedback_can_id[i]);
            hex(pd_, f.feedback_payload[i]);
            std::fprintf(pd_,
                         ",%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%u,%d,%lld,%lld,%u,%d",
                         c.target_unclipped[i],
                         c.target[i],
                         c.torque_unclipped[i],
                         c.torque_clipped[i],
                         hip ? t.candidate.hips[j] : t.candidate.wheels[j],
                         hip ? o.applied.hips[j] : o.applied.wheels[j],
                         cmd.id,
                         code,
                         (long long)(submit ? submit->begin_ns : -1),
                         (long long)(submit ? submit->end_ns : -1),
                         unsigned(submit && submit->accepted),
                         submit ? int(submit->kind) : -1);
        }
        array(pd_, input.observation);
        array(pd_, input.history);
        array(pd_, c.applied.action);
        array(pd_, c.action_used);
        for (unsigned i = 19; i < 25; ++i)
            std::fprintf(pd_, ",%.9g", input.observation[i]);
        array(pd_, c.pd_position);
        array(pd_, c.pd_velocity);
        const auto& h = t.command.height_capture;
        std::fprintf(pd_,
                     ",%u,%u,%.9g,%.9g,%u,%lld,%lld,%lld,%u,%u,%llu,%.9g,%.9g,%u,%llu,%lld,%u",
                     unsigned(h.active),
                     h.stage,
                     h.target_m,
                     h.command_m,
                     unsigned(h.transitioning),
                     (long long)h.transition_begin_ns,
                     (long long)h.transition_end_ns,
                     (long long)h.hold_ns,
                     unsigned(h.hold_ready),
                     unsigned(h.edge_ready),
                     (unsigned long long)h.advances,
                     t.command.operator_vx_unclipped,
                     t.command.operator_yaw_unclipped,
                     f.captured_can_count,
                     (unsigned long long)f.captured_can_overflow,
                     (long long)c.height_pd_hold_ns,
                     unsigned(c.height_pd_hold_ns >= 22000000000LL));
        std::fprintf(pd_, ",%u,%.9g", unsigned(t.down_ramp_active), t.down_ramp_cap);
        std::fprintf(pd_, ",%u,%.9g,%u,%u,%d", unsigned(t.command.step_selected), t.command.step_model_height,
                     unsigned(t.step_handback), unsigned(t.step_wait_center),
                     t.policy_requested ? int(t.policy.profile) : -1);
        std::fprintf(pd_, ",%u,%u,%u,%u,%u,%.9g,%.9g", unsigned(t.step_switch_up), t.step_phase,
                     unsigned(t.step_completed), unsigned(t.step_rearmed), t.step_support_ticks,
                     t.step_rise_m, t.step_travel_m);
        std::fprintf(pd_, ",%u,%u,%u,%u,%u", unsigned(t.command.jump_crouching),
                     unsigned(t.step_ready), unsigned(t.step_auto), unsigned(t.step_aborted),
                     unsigned(t.step_zero_hold));
        std::fprintf(pd_, ",%u,%u,%llu,%lld,%u,%u,%u,%u", unsigned(t.command.step_standby),
                     unsigned(t.step_visual_trigger), (unsigned long long)t.step_depth.frame,
                     (long long)t.step_depth.capture_ns, t.step_depth.valid_pixels, t.step_depth.hits,
                     unsigned(t.step_depth.match), t.step_confirmed_frames);
        std::fprintf(pd_, ",%u,%u,%u", t.step_depth.second_score, t.step_levels, t.step_recoveries);
        const char* reason = t.step_return == StepReturn::Ready ? "ready" :
                             t.step_return == StepReturn::Fallback ? "fallback" :
                             t.step_return == StepReturn::Manual ? "manual" : "none";
        std::fprintf(pd_, ",%u,%u,%s", t.step_wait_ms, t.step_calm_ms, reason);
        std::fputc('\n', pd_);
    }

    void raw_can_rows(const ControlRecord& r) {
        const auto& f = r.feedback;
        if (f.captured_can_count > f.captured_can.size())
            throw std::runtime_error("Invalid captured CAN count");
        for (unsigned i = 0; i < f.captured_can_count; ++i) {
            const auto& v = f.captured_can[i];
            std::fprintf(raw_can_,
                         "%lld,%llu,%llu,%llu,%lld,%llu,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,",
                         (long long)r.control.now_ns,
                         (unsigned long long)r.log_sequence,
                         (unsigned long long)r.log_dropped_before,
                         (unsigned long long)f.captured_can_overflow,
                         (long long)v.host_monotonic_ns,
                         (unsigned long long)v.sdk_timestamp_raw,
                         v.device_index,
                         unsigned(v.channel),
                         v.id,
                         unsigned(v.length),
                         unsigned(v.can_fd),
                         unsigned(v.brs),
                         unsigned(v.extended),
                         unsigned(v.remote),
                         unsigned(v.error_state_indicator),
                         unsigned(v.direction_raw),
                         unsigned(v.ack_raw));
            for (unsigned n = 0; n < std::min<std::size_t>(v.length, v.data.size()); ++n)
                std::fprintf(raw_can_, "%02x", unsigned(v.data[n]));
            std::fputc('\n', raw_can_);
        }
        if (f.captured_can_overflow)
            throw std::runtime_error("Raw CAN capture batch overflow");
    }

    static bool saturated(const RlCapture& c) {
        for (unsigned i = 0; i < 6; ++i)
            if (c.torque_unclipped[i] != c.torque_clipped[i] || c.target_unclipped[i] != c.target[i])
                return true;
        return false;
    }
};
}
