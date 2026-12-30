// 适配板端过程算法，并隔离不同控制器实例的状态。
#include "board_controller.hpp"
#include "control/math.hpp"
#include "runtime/feedback_deadlines.hpp"
#include "control/portable_board/air_detection.hpp"
#include "control/portable_board/control_condition.hpp"
#include "control/portable_board/fallen_process.hpp"
#include "control/portable_board/jump_process.hpp"
#include "control/portable_board/stair_detection.hpp"
#include "control/portable_board/stair_process.hpp"
#include "control/portable_board/leg_balance.hpp"
#include "control/portable_board/slip.hpp"
#include "control/portable_board/pitch_world.hpp"
#include "control/portable_board/parameter_initialization.hpp"
#include <algorithm>
#include <chrono>
#include <cstring>

namespace direct::control {
namespace {
// 移植算法使用线程局部诊断状态；进入/退出作用域时切换快照，隔离各控制器的历史。
struct Globals {
    air_detection_t air{};
    fallen_detection_t fallen{};
    control_condition_t condition{};
    fallen_process_ctx_t recovery{};
    jump_process_t jump{};
    stair_process_t stair{};
    stair_detection_t stair_detector{};
    air_param_t air_parameters = Board_Default_air_param();
    fallen_detection_param_t fallen_parameters = Board_Default_fallen_detection_param();
    control_condition_param_t condition_parameters = Board_Default_control_condition_param();
    slip_param_t slip_parameters = Board_Default_slip_param();
    fallen_process_param_t recovery_parameters = Board_Default_fallen_process_param();
};

Globals capture() {
    Globals g;
    g.air = air_detection;
    g.fallen = fallen_detection;
    g.condition = control_condition;
    g.recovery = fallen_process_control;
    g.jump = jump_process;
    g.stair = stair_process;
    g.stair_detector = stair_detection;
    g.air_parameters = air_param;
    g.fallen_parameters = fallen_detection_param;
    g.condition_parameters = control_condition_param;
    g.slip_parameters = slip_param;
    g.recovery_parameters = fallen_process_param;
    return g;
}

void load(const Globals& g) {
    air_detection = g.air;
    fallen_detection = g.fallen;
    control_condition = g.condition;
    fallen_process_control = g.recovery;
    jump_process = g.jump;
    stair_process = g.stair;
    stair_detection = g.stair_detector;
    air_param = g.air_parameters;
    fallen_detection_param = g.fallen_parameters;
    control_condition_param = g.condition_parameters;
    slip_param = g.slip_parameters;
    fallen_process_param = g.recovery_parameters;
}

struct ModelScope {
    Globals previous = capture();
    Globals& owned;
    const machine_cfg_t* old_machine = machine;

    ModelScope(Globals& g, const machine_cfg_t& model) : owned(g) {
        load(g);
        machine = &model;
    }

    ~ModelScope() {
        owned = capture();
        load(previous);
        machine = old_machine;
    }
};

leg_state_t adapt_leg(const LegState& leg, const FeedbackFrame& f, unsigned side, const ChassisConfig& cfg) {
    leg_state_t out{};
    const unsigned i = 2 * side;
    out.config = {cfg.upper_length, cfg.lower_length, cfg.leg_angle_offset[side]};
    out.input = {f.hip_position[i] + pi, f.hip_position[i + 1], f.hip_velocity[i], f.hip_velocity[i + 1]};
    auto& o = out.output;
    o.virtual_leg_length = leg.length;
    o.virtual_leg_angle = leg.angle;
    o.d_virtual_leg_length = leg.length_rate;
    o.d_virtual_leg_angle = leg.angle_rate;
    o.valid = o.force_valid = uint8_t(leg.valid);
    for (unsigned r = 0; r < 2; ++r)
        for (unsigned c = 0; c < 2; ++c) {
            o.leg_jac[r][c] = leg.jacobian[r][c];
            o.force_map[c][r] = leg.jacobian[r][c];
        }
    o.force_det = o.force_map[0][0] * o.force_map[1][1] - o.force_map[0][1] * o.force_map[1][0];
    return out;
}

imu_state_t adapt_imu(const ImuState& body) {
    imu_state_t out{};
    std::copy(body.quaternion.begin(), body.quaternion.end(), out.quat);
    std::copy(body.gyro.begin(), body.gyro.end(), out.gyro_rad_s);
    std::copy(body.acceleration.begin(), body.acceleration.end(), out.acc_g);
    // 原算法的 ATTITUDE_ROLL 对应物理俯仰；pitch_world 与欧拉角保持独立。
    out.euler_rad[ATTITUDE_PITCH] = body.roll;
    out.euler_rad[ATTITUDE_ROLL] = body.pitch;
    out.euler_rad[ATTITUDE_YAW] = body.yaw;
    for (unsigned i = 0; i < 3; ++i)
        out.euler_deg[i] = out.euler_rad[i] * 180.0f / pi;
    const auto* q = out.quat;
    const float r20 = 2 * (q[1] * q[3] - q[0] * q[2]), r21 = 2 * (q[2] * q[3] + q[0] * q[1]),
                r22 = 1 - 2 * (q[1] * q[1] + q[2] * q[2]);
    out.accel_vertical = (r20 * out.acc_g[0] - r21 * out.acc_g[1] - r22 * out.acc_g[2] - 1) * 9.81f;
    out.online = uint8_t(body.valid && std::isfinite(out.accel_vertical));
    out.pitch_world_valid = uint8_t(out.online && Pitch_World_Calc(body.pitch, out.quat, &out.pitch_world));
    return out;
}
}

struct BoardController::Impl {
    struct control_frame_t {
        imu_state_t imu{};
        leg_state_t left{}, right{};
        rc_command_t rc{};
        leg_compensation_values_t compensation{};
        float wheel_vel[2]{}, joint_torque[4]{};
        float height = 0, process_dt = MACHINE_LQR_DT;
        uint32_t now_ms = 0;
        uint8_t height_valid = 0, drive_permit = 0, joint_ready = 0, fallen = 0, landed = 0,
                nonfallen_drive_permit = 0, recovery_permit = 0, entered_fallen = 0,
                compensation_requested = 0;
    } frame;

    enum PostPhase {
        CONTROL_POSTPROCESS_RUN,
        CONTROL_POSTPROCESS_WITHDRAW_WAIT,
        CONTROL_POSTPROCESS_RECHECK
    };

    struct {
        PostPhase phase = CONTROL_POSTPROCESS_RUN;
        uint32_t wait_start_ms = 0, flight_start_ms = 0;
        uint8_t flight_timing = 0, recovery_retry = 0, exhausted = 0;
    } control_postprocess;

    struct {
        uint8_t fallen = 0;
    } robot_state;

    ChassisConfig config;
    machine_cfg_t model = Board_Default_Parameters();
    Globals globals;
    lqr_state_t lqr_state{};
    leg_balance_t leg_balance{};
    slip_state_t slip_control{};
    fallen_process_ctx_t stair_normal_control{};
    rc_command_t rc_command{};
    bool lqr_running = false, stair_owned_previous = false, waiting_ = true, last_jump = false,
         jump_gesture_seeded = false;
    int64_t observed_ns = -1;
    BoardDiagnostics diagnostic{};
    std::optional<float> length_reset;

    motion_guard_t motion_guard{};
    const lqr14::Bank& bank;
    const lqr14::Bank& air_bank;
    lqr14::Shadow feedback14;
    lqr14::NormalFrame normal14{};
    lqr14::Parking parking;
    lqr14::TravelDamping travel_damping;

    explicit Impl(const ChassisConfig& cfg, const lqr14::Bank& gains)
        : config(cfg), bank(gains.requireJoint()), air_bank(lqr14::Bank::installedAir()), feedback14(bank) {
        model.lqr = cfg.lqr;
        model.rc = cfg.rc;
        model.stair = cfg.stair;
        model.jump = cfg.jump;
        model.imu = cfg.imu;
        model.compensation = cfg.compensation;
        model.recovery = cfg.recovery;
        globals.air_parameters = cfg.air;
        globals.fallen_parameters = cfg.fallen;
        globals.condition_parameters = cfg.condition;
        globals.slip_parameters = cfg.slip;
        globals.recovery_parameters = cfg.recovery_process;
        model.leg.leg_lu = cfg.upper_length;
        model.leg.leg_lg = cfg.lower_length;
        model.leg.leg_len_min = cfg.min_leg_length;
        model.leg.leg_len_max = cfg.max_leg_length;
        for (unsigned i = 0; i < 2; ++i)
            model.leg.leg_off_phi0[i] = cfg.leg_angle_offset[i];
        model.wheel.dji_gear_ratio = cfg.wheel_reduction;
        model.wheel.dji_trq_clamp = cfg.wheel_torque_limit;
        ModelScope scope(globals, model);
        LQR_Init(&lqr_state);
        Leg_Balance_Init(&leg_balance);
        Slip_Reset(&slip_control);
        Fallen_Process_Init(&fallen_process_control);
        Fallen_Process_Init(&stair_normal_control);
        fallen_process_control.lifecycle.enabled = uint8_t(cfg.ground_recovery);
        fallen_process_control.lifecycle.recovery_enabled = uint8_t(cfg.inverted_recovery);
        Jump_Process_Init(&jump_process);
        Stair_Process_Init(&stair_process);
        Stair_Detection_Reset(&stair_detection);
        Air_Detection_Reset(&air_detection);
        Fallen_Detection_Reset(&fallen_detection);
        Control_Condition_Reset(&control_condition);
    }

    uint8_t output_task_lqr_engaged() const {
        return uint8_t(lqr_running);
    }

    void reset_normal14() {
        feedback14.reset();
        parking.reset();
        travel_damping = {};
        normal14 = {};
    }

    // 本拍十四态和物理量只采样一次，记录器直接读取该快照。
    bool make_input14(lqr14::Input& input) const {
        const auto& s = lqr_state;
        const auto& leg = leg_balance;
        input = {};
        static_assert(LQR_X_NUM == std::tuple_size<decltype(input.x)>::value);
        std::copy_n(s.x, LQR_X_NUM, input.x.begin());
        std::copy_n(s.target, LQR_X_NUM, input.target.begin());
        std::copy_n(leg.base_force, 2, input.support.begin());
        input.guardActive = motion_guard.valid;
        input.yawLimit = motion_guard.yaw_limit;
        input.speed = s.target[LQR_X_DS];
        input.yawRate = s.target[LQR_X_DPHI];
        input.lengthCommand = std::max(s.leg_length_target[0], s.leg_length_target[1]);
        const auto& comp = frame.compensation;
        if ((GAS_SPRING_COMP_ENABLE && model.compensation.spring && !comp.spring.valid) ||
            (model.compensation.gravity && !comp.gravity.valid))
            return false;
        for (unsigned i = 0; i < 2; ++i) {
            const auto& measured = (i ? frame.right : frame.left).output;
            if (!measured.force_valid)
                return false;
            input.length[i] = measured.virtual_leg_length;
            input.reference[i] = leg.length_ramp[i].out;
            input.rate[i] = leg.length_ref_rate[i];
            for (unsigned j = 0; j < 2; ++j) {
                const auto hip = 2 * i + j;
                input.forceMap[hip] = measured.force_map[j][0];
                input.torqueMap[hip] = measured.force_map[j][1];
                if (GAS_SPRING_COMP_ENABLE && model.compensation.spring)
                    input.spring[hip] = comp.spring.delta_dm[hip];
                if (model.compensation.gravity)
                    input.gravity[hip] = comp.gravity.delta_dm[hip];
            }
        }
        return true;
    }

    // 接地平衡只执行一次联合反馈，直接写过程输出及跳跃交接所需的 F/Tp/轮矩。
    void compute_normal14(torque_output_t& torque) {
        auto& leg = leg_balance;
        auto& s = lqr_state;
        if (!Leg_Normal_Reference(&leg, &s, &frame.left, &frame.right, MACHINE_LQR_DT))
            return;

        motion_guard_input_t budget{};
        std::copy_n(s.len, 2, budget.length);
        budget.length_target = std::max(s.leg_length_target[0], s.leg_length_target[1]);
        budget.velocity = s.ds_kf;
        budget.yaw_rate = s.x[LQR_X_DPHI];
        budget.track = model.lqr.turn_comp.track;
        budget.height_offset = model.lqr.turn_comp.height_offset;
        budget.yaw_max = model.rc.yaw_max;
        budget.dt = MACHINE_LQR_DT;
        if (!Motion_Guard_Budget(&motion_guard, &model.lqr.motion_guard, &budget))
            return;

        auto& input = normal14.input;
        if (!make_input14(input))
            return;
        const auto start = std::chrono::steady_clock::now();
        const bool bothSupported = air_detection.valid && !air_detection.flight &&
                                   air_detection.leg[0].force > air_param.force_off &&
                                   air_detection.leg[1].force > air_param.force_off;
        parking.prepare(input, bothSupported);
        travel_damping.apply(input, s.roll_rate);
        // 与 LQR_State_Update 相同的轮速修正。只在已锁点、两腿均有支撑时补低腿阻尼。
        if (input.phase == lqr14::Phase::Hold && bothSupported) {
            const double length = .5 * (input.length[0] + input.length[1]);
            const double wheel = .5 * model.wheel.wheel_r *
                                 (frame.wheel_vel[0] + frame.wheel_vel[1] - input.x[5] - input.x[7] - 4. * input.x[9]);
            input.parkShare = std::clamp((.20 - length) / .06, 0., 1.);
            input.relativeWheelSpeed = wheel - input.x[1];
        }
        normal14.command = feedback14.step(input);
        normal14.allocation = {};
        normal14.compute_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::steady_clock::now() - start).count();
        const auto& y = normal14.command;
        if (y.phase == lqr14::Phase::Invalid)
            return;

        s.x[LQR_X_S] = static_cast<float>(input.x[0]);
        write_normal14(torque);
    }

    void write_normal14(torque_output_t& torque) {
        const auto& y = normal14.command;
        auto& leg = leg_balance;
        for (unsigned i = 0; i < 2; ++i) {
            leg.F[i] = static_cast<float>(y.axial[i]);
            leg.Tp[i] = static_cast<float>(y.swing[i]);
            leg.wheel[i] = torque.dji[i] = static_cast<float>(y.wheels[i]);
        }
        std::copy(y.hips.begin(), y.hips.end(), torque.dm);
        torque.valid = 1;
        leg.compensation.saturated = y.hipLimited;
    }

#include "board_orchestration.inc"

    void reset_control() {
        ModelScope scope(globals, model);
        LQR_Idle();
        LQR_Init(&lqr_state);
        Slip_Reset(&slip_control);
        Fallen_Process_Reset(&fallen_process_control);
        Fallen_Process_Reset(&stair_normal_control);
        Stair_Process_Reset(&stair_process);
        Jump_Process_Reset(&jump_process);
        stair_owned_previous = false;
        last_jump = false;
        jump_gesture_seeded = false;
        diagnostic = {};
        waiting_ = true;
        length_reset.reset();
    }

    void observe(const FeedbackFrame& in,
                 const EstimatedFeedback& state,
                 const ControlRequest& request,
                 bool drive,
                 bool rl_handover = false,
                 const ManualBenchPermit* manual = nullptr) {
        // 适配反馈与操作命令，更新检测器，再保存本实例的过程状态。
        if (observed_ns == in.now_ns)
            return;
        const float elapsed = observed_ns >= 0 && in.now_ns > observed_ns
                                  ? float(in.now_ns - observed_ns) / 1000000000.0f
                                  : MACHINE_LQR_DT;
        observed_ns = in.now_ns;
        normal14.command.phase = lqr14::Phase::Invalid;
        ModelScope scope(globals, model);
        frame = {};
        frame.process_dt = elapsed;
        frame.now_ms = uint32_t(in.now_ns / 1000000);
        frame.imu = adapt_imu(state.imu);
        frame.left = adapt_leg(state.legs[0], in, 0, config);
        frame.right = adapt_leg(state.legs[1], in, 1, config);
        for (unsigned i = 0; i < 4; ++i)
            frame.joint_torque[i] = in.hip_torque[i];
        for (unsigned i = 0; i < 2; ++i)
            frame.wheel_vel[i] = in.wheel_velocity[i];
        frame.height_valid = Leg_Height_Estimate(&frame.left, &frame.right, &frame.height);
        bool fresh = in.imu_valid && source_fresh(in.now_ns, in.imu_received_ns, config.serial_timeout_ns);
        for (unsigned i = 0; i < in.motor_received_ns.size(); ++i) {
            const auto limit = i < 4 ? config.active_dm_timeout_ns : config.dji_timeout_ns;
            fresh &= source_fresh(in.now_ns, in.motor_received_ns[i], limit);
        }
        frame.joint_ready = uint8_t(in.motors_valid && in.hips_enabled && fresh && !in.transport_fault &&
                                    !in.hip_fault_confirmed);
        frame.drive_permit = uint8_t(drive && frame.joint_ready);
        frame.recovery_permit = frame.nonfallen_drive_permit = frame.drive_permit;
        // 这里只适配原算法的操作命令结构；台架许可来自固定授权期限，不伪造遥控反馈。
        frame.rc.online =
            uint8_t(manual ? manual->valid_at(in.now_ns)
                           : (in.remote_valid &&
                              source_fresh(in.now_ns, in.remote_received_ns, config.serial_timeout_ns)));
        frame.rc.mode.strategy = request.mode == Mode::Lqr  ? CTRL_STRATEGY_LQR
                                 : request.mode == Mode::Rl ? CTRL_STRATEGY_RL
                                                            : CTRL_STRATEGY_DISABLE;
        frame.rc.mode.rc_enable = uint8_t(request.mode != Mode::Idle);
        frame.rc.mode.engage = uint8_t(request.operator_enabled);
        frame.rc.velocity_target = request.velocity;
        frame.rc.yaw_rate_target = request.yaw_rate;
        frame.rc.leg_length_target = request.leg_length;
        frame.rc.jump_sticks_active = uint8_t(request.jump);
        rc_command = frame.rc;
        diagnostic.stair_flags = 0;
        diagnostic.stair_deviation = {};
        diagnostic.stair_acceleration = {};
        frame.entered_fallen = Control_Detection_Update(&frame, rl_handover, request.lqr_action == LqrAction::Stair);
        diagnostic.stair_events = stair_detection.events;
        Control_Model_Prepare(&frame);
        // RL仅调用observe，也必须发布本拍几何，不能沿用上次LQR快照。
        diagnostic.body_pitch = state.imu.pitch;
        diagnostic.body_roll = state.imu.roll;
        diagnostic.yaw_rate = state.imu.gyro[2];
        diagnostic.vertical_accel = frame.imu.accel_vertical;
        diagnostic.measured_length = {frame.left.output.virtual_leg_length,
                                      frame.right.output.virtual_leg_length};
        diagnostic.measured_angle = {frame.left.output.virtual_leg_angle,
                                     frame.right.output.virtual_leg_angle};
        diagnostic.geometry_height = frame.height;
        diagnostic.geometry_height_valid = frame.height_valid;
        diagnostic.observation_valid = control_condition.valid;
        diagnostic.air_valid = air_detection.valid;
        diagnostic.flight = air_detection.flight;
        diagnostic.landed = frame.landed;
        for (unsigned i = 0; i < 2; ++i)
            diagnostic.support_force[i] = air_detection.leg[i].force;
    }

    void publish() {
        // 将内部过程、接触力和限幅诊断整理为对外只读快照。
        diagnostic.measured_length = {frame.left.output.virtual_leg_length,
                                      frame.right.output.virtual_leg_length};
        diagnostic.measured_angle = {frame.left.output.virtual_leg_angle,
                                     frame.right.output.virtual_leg_angle};
        diagnostic.geometry_height = frame.height;
        diagnostic.geometry_height_valid = frame.height_valid;
        diagnostic.compensation_requested = frame.compensation_requested;
        diagnostic.spring_model_valid = frame.compensation.spring.valid;
        diagnostic.gravity_model_valid = frame.compensation.gravity.valid;
        std::copy_n(frame.compensation.spring.delta_dm, 4, diagnostic.spring_delta.begin());
        std::copy_n(frame.compensation.gravity.delta_dm, 4, diagnostic.gravity_delta.begin());
        diagnostic.height_control_valid = leg_balance.height_valid;
        diagnostic.height_estimate = lqr_state.x[LQR_X_HEIGHT];
        diagnostic.height_reference = lqr_state.target[LQR_X_HEIGHT];
        diagnostic.height_trim = leg_balance.height_trim;
        diagnostic.compensation_saturated = leg_balance.compensation.saturated;
        diagnostic.body_pitch = frame.imu.euler_rad[ATTITUDE_ROLL];
        diagnostic.body_roll = frame.imu.euler_rad[ATTITUDE_PITCH];
        diagnostic.recovery_phase = fallen_process_control.lifecycle.phase;
        diagnostic.recovery_fault = fallen_process_control.lifecycle.fault;
        diagnostic.recovery_retry = control_postprocess.recovery_retry;
        diagnostic.post_phase = uint8_t(control_postprocess.phase);
        diagnostic.recovery_exhausted = control_postprocess.exhausted;
        diagnostic.jump_phase = jump_process.phase;
        diagnostic.jump_reason = jump_process.exit_reason;
        diagnostic.stair_phase = stair_process.phase;
        diagnostic.stair_reason = stair_process.exit_reason;
        for (unsigned i = 0; i < 2; ++i) {
            diagnostic.support_force[i] = air_detection.leg[i].force;
            diagnostic.axial_force[i] = leg_balance.F[i];
            diagnostic.swing_torque[i] = leg_balance.Tp[i];
            diagnostic.length_target[i] = leg_balance.length_ramp[i].out;
            diagnostic.angle_target[i] = model.lqr.reference.leg_trim[i];
            if (diagnostic.route == BoardRoute::Fallen || diagnostic.route == BoardRoute::Inverted) {
                diagnostic.length_target[i] = fallen_process_control.actuator.length_ramp[i].out;
                diagnostic.angle_target[i] = fallen_process_control.actuator.angle_target[i];
            } else if (diagnostic.route == BoardRoute::Stair) {
                diagnostic.length_target[i] = stair_process.length_target[i];
                diagnostic.angle_target[i] = stair_process.angle_ramp[i].out;
            } else if (diagnostic.route == BoardRoute::Jump && jump_process.phase != JUMP_PROCESS_CROUCH) {
                diagnostic.length_target[i] = jump_process.length_target[i];
                diagnostic.angle_target[i] = model.lqr.reference.leg_trim[i];
                diagnostic.axial_force[i] = jump_process.force[i];
                diagnostic.swing_torque[i] = jump_process.torque[i];
            }
        }
    }

    void run_lqr(torque_output_t& torque) {
        if (Control_Postprocess_Inhibited()) {
            LQR_Idle();
            Slip_Reset(&slip_control);
            lqr_state.yaw_target = lqr_state.x[LQR_X_PHI];
        } else if (!frame.drive_permit || !frame.rc.mode.engage) {
            if (control_condition.condition == CONTROL_FALLEN && fallen_process_control.lifecycle.enabled &&
                fallen_process_control.lifecycle.phase != FALLEN_PROCESS_IDLE && frame.rc.mode.engage)
                Compute_LQR_Fallen_Process(&frame, &torque);
            else
                LQR_Idle();
        } else if (!control_condition.valid) {
        } else if (control_condition.condition == CONTROL_FALLEN) {
            if (fallen_process_control.lifecycle.enabled)
                Compute_LQR_Fallen_Process(&frame, &torque);
        } else if (control_condition.condition == CONTROL_FLIGHT && !air_param.control_enabled) {
        } else if (LQR_Engage_Update(&frame))
            Compute_LQR(&frame, &torque);
        else
            LQR_Idle();
        Control_Postprocess_Flight_Update(
            uint8_t(frame.drive_permit && frame.rc.mode.engage && control_condition.valid &&
                    control_condition.condition == CONTROL_FLIGHT && air_detection.applied && torque.valid),
            frame.now_ms);
        if (Control_Postprocess_Inhibited()) {
            Torque_Output_Clear(&torque);
            LQR_Idle();
        }
        control_condition.normal_ready =
            uint8_t(control_condition.valid && control_condition.condition == CONTROL_NORMAL && torque.valid);
    }

    jump_process_input_t jump_input(bool normal_valid) {
        jump_process_input_t input{};
        input.leg[0] = &frame.left;
        input.leg[1] = &frame.right;
        input.compensation = &frame.compensation;
        input.pitch = frame.imu.euler_rad[ATTITUDE_ROLL];
        input.pitch_rate = frame.imu.gyro_rad_s[1];
        input.roll = frame.imu.euler_rad[ATTITUDE_PITCH];
        input.roll_rate = frame.imu.gyro_rad_s[0];
        input.now_ms = frame.now_ms;
        input.support_valid = air_detection.valid;
        input.normal_valid = uint8_t(normal_valid);
        input.permit = uint8_t(frame.drive_permit && frame.joint_ready && frame.rc.mode.engage);
        for (unsigned i = 0; i < 2; ++i) {
            input.support[i] = air_detection.leg[i].force;
            input.normal_torque[i] = leg_balance.Tp[i];
            input.normal_wheel[i] = leg_balance.wheel[i];
            const float length =
                i ? frame.right.output.virtual_leg_length : frame.left.output.virtual_leg_length;
            const float fraction = clampf((length - 0.14f) / 0.19f, 0, 1);
            input.static_force[i] =
                machine->lqr.roll_height.support_force[i] +
                (MACHINE_HEIGHT_TRIM_ENABLE
                     ? MACHINE_HEIGHT_TRIM_LOW_N +
                           fraction * (MACHINE_HEIGHT_TRIM_HIGH_N - MACHINE_HEIGHT_TRIM_LOW_N)
                     : 0);
        }
        return input;
    }

    TorqueCommand compute_compensation() {
        TorqueCommand result{};
        waiting_ = false;
        diagnostic.route = BoardRoute::Compensation;
        // 腿的竖直投影会随摆角变短；独立补偿不使用 LQR 的低高度起立判据。
        if (!frame.nonfallen_drive_permit || !fallen_detection.valid || fallen_detection.inverted) {
            diagnostic.route = fallen_detection.inverted ? BoardRoute::Inverted : BoardRoute::Failed;
            publish();
            return result;
        }
        const bool spring = GAS_SPRING_COMP_ENABLE && config.spring_compensation && model.compensation.spring;
        const bool gravity = config.gravity_compensation && model.compensation.gravity;
        frame.compensation_requested =
            uint8_t((spring ? LEG_COMP_SPRING : 0) | (gravity ? LEG_COMP_GRAVITY_WORLD : 0));
        Leg_Compensation_Prepare(
            &frame.compensation, &frame.left, &frame.right, &frame.imu, frame.compensation_requested);
        // 关闭重力时，叠加器接收有效的零项；实时诊断仍保留实际模型状态。
        gravity_comp_result_t zero_gravity{};
        zero_gravity.valid = 1;
        const auto& gravity_term = gravity ? frame.compensation.gravity : zero_gravity;
        const float base[4]{};
        compensation_debug_t debug{};
        result.valid = Leg_Compensation_Apply_Mode(&frame.compensation.spring,
                                                   &gravity_term,
                                                   base,
                                                   model.hip.dm_trq_clamp,
                                                   uint8_t(spring),
                                                   result.hips.data(),
                                                   &debug);
        publish();
        diagnostic.compensation_saturated = debug.saturated;
        return result;
    }

    TorqueCommand compute(const FeedbackFrame& in,
                          const EstimatedFeedback& state,
                          const ControlRequest& request) {
        // 1. 更新观测，切入本实例状态并识别跳跃手势沿。
        observe(in, state, request, true);
        ModelScope scope(globals, model);
        if (request.mode == Mode::Compensation)
            return compute_compensation();
        torque_output_t torque{};
        waiting_ = false;
        diagnostic.jump_rejected = request.jump && !model.jump.process.confirmed;
        const bool edge = jump_gesture_seeded && request.jump && !last_jump;
        last_jump = request.jump;
        jump_gesture_seeded = true;
        // 2. 按动作所有权运行台阶，或普通平衡/自起与跳跃过程。
        if (Stair_Process_Owns_Output(&stair_process)) {
            if (!stair_owned_previous)
                Control_Stair_Balance_Reset();
            stair_owned_previous = true;
            Compute_Stair(&frame, &torque);
            diagnostic.route = BoardRoute::Stair;
        } else {
            if (stair_owned_previous) {
                Control_Stair_Balance_Reset();
                stair_owned_previous = false;
            }
            // 先消费一次过程切换，再重建平衡状态；沿用原执行顺序和重试预算。
            if (frame.entered_fallen) {
                Fallen_Process_Reset(&fallen_process_control);
                fallen_process_control.lifecycle.retry = control_postprocess.recovery_retry;
                frame.entered_fallen = 0;
            }
            Control_State_Update(&frame, 0);
            const bool normal_permitted = frame.drive_permit && control_condition.valid &&
                                          control_condition.condition == CONTROL_NORMAL &&
                                          !Control_Postprocess_Inhibited();
            if (!normal_permitted)
                Leg_Height_Reset(&leg_balance);
            if (jump_process.phase == JUMP_PROCESS_CROUCH)
                frame.rc.leg_length_target =
                    0.5f * (jump_process.length_target[0] + jump_process.length_target[1]);
            if (jump_process.phase == JUMP_PROCESS_LAND || jump_process.phase == JUMP_PROCESS_HANDOFF)
                frame.rc.leg_length_target = model.jump.process.land_len;
            if (jump_process.phase == JUMP_PROCESS_HANDOFF)
                Control_Condition_Recovery_Ready(&control_condition);
            run_lqr(torque);
            diagnostic.route = control_condition.condition == CONTROL_FALLEN
                                   ? (fallen_detection.inverted ? BoardRoute::Inverted : BoardRoute::Fallen)
                               : control_condition.condition == CONTROL_FLIGHT ? BoardRoute::Flight
                                                                               : BoardRoute::Normal;
            const bool ordinary =
                torque.valid && control_condition.valid && control_condition.condition == CONTROL_NORMAL;
            auto ji = jump_input(ordinary);
            if (edge && !Stair_Process_Owns_Output(&stair_process) && control_condition.normal_ready) {
                if (!Jump_Process_Begin(&jump_process, &model.jump.process, &ji))
                    diagnostic.jump_rejected = true;
            }
            if (jump_process.phase != JUMP_PROCESS_IDLE) {
                if (Jump_Process_Advance_Exit(&jump_process, &model.jump.process, frame.now_ms)) {
                    Air_Detection_Reset(&air_detection);
                    Control_Condition_Reset(&control_condition);
                }
                if (jump_process.phase == JUMP_PROCESS_RECHECK) {
                    if (control_condition.valid)
                        Jump_Process_Reset(&jump_process);
                    else
                        Torque_Output_Clear(&torque);
                } else {
                    const bool was_handoff = jump_process.phase == JUMP_PROCESS_HANDOFF;
                    Jump_Process_Update(&jump_process, &model.jump.process, &ji, frame.process_dt, &torque);
                    if (was_handoff && jump_process.phase == JUMP_PROCESS_HANDOFF && ji.normal_valid) {
                        Jump_Process_Complete(&jump_process, frame.now_ms);
                        length_reset = model.jump.process.land_len;
                    }
                }
                diagnostic.route = BoardRoute::Jump;
            }
        }
        if (frame.landed) {
            length_reset = frame.rc.leg_length_target;
        }
        if (Control_Postprocess_Inhibited()) {
            diagnostic.route = BoardRoute::WithdrawWait;
            waiting_ = !control_postprocess.exhausted;
        }
        if (!control_condition.valid && !torque.valid)
            waiting_ = true;
        if (stair_process.phase == STAIR_PROCESS_WAIT || stair_process.phase == STAIR_PROCESS_RECHECK ||
            jump_process.phase == JUMP_PROCESS_WAIT || jump_process.phase == JUMP_PROCESS_RECHECK)
            waiting_ = true;
        if (control_postprocess.exhausted) {
            waiting_ = false;
            diagnostic.route = BoardRoute::Failed;
        }
        if (!torque.valid && !waiting_) {
            diagnostic.route = BoardRoute::Failed;
        }
        if (diagnostic.route == BoardRoute::Normal && !control_condition.valid)
            diagnostic.route = BoardRoute::Observe;
        // 动作归属确定后才分配。跳跃、台阶、空中和自起不借用 D2；驻车状态不重复推进。
        auto& y = normal14.command;
        if (diagnostic.route == BoardRoute::Normal && torque.valid && y.phase != lqr14::Phase::Invalid &&
            (y.wheelLimited || y.hipLimited)) {
            const auto start = std::chrono::steady_clock::now();
            normal14.allocation = lqr14::allocateD2(normal14.input, bank.wheelLimit(), bank.hipLimit(), y);
            if (normal14.allocation.status == lqr14::D2Result::Status::Allocated)
                write_normal14(torque);
            normal14.compute_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(
                                       std::chrono::steady_clock::now() - start).count();
        }
        // 3. 发布过程诊断并返回本拍关节力矩。
        publish();
        if (!torque.valid || diagnostic.route != BoardRoute::Normal) {
            reset_normal14();
        } else {
            // 只提交最终有效 NORMAL 的制动历史，D2 保留了分配前的触限标志。
            parking.commit(y);
            if (normal14.input.yawCaptured)
                lqr_state.yaw_target = static_cast<float>(normal14.input.yawAnchor);
        }
        TorqueCommand out;
        out.valid = torque.valid;
        std::copy_n(torque.dm, 4, out.hips.begin());
        std::copy_n(torque.dji, 2, out.wheels.begin());
        return out;
    }
};

BoardController::BoardController(const ChassisConfig& cfg, const lqr14::Bank& bank)
    : impl_(std::make_unique<Impl>(cfg, bank)) {
}

BoardController::~BoardController() = default;

void BoardController::reset() {
    impl_->reset_control();
}

void BoardController::observe(const FeedbackFrame& f,
                              const EstimatedFeedback& s,
                              const ControlRequest& r,
                              bool drive,
                              bool rl_handover) {
    impl_->observe(f, s, r, drive, rl_handover);
}

TorqueCommand BoardController::step(const FeedbackFrame& f,
                                    const EstimatedFeedback& s,
                                    const ControlRequest& r) {
    return impl_->compute(f, s, r);
}

TorqueCommand BoardController::step_manual_bench(const FeedbackFrame& f,
                                                 const EstimatedFeedback& s,
                                                 const ControlRequest& r,
                                                 const ManualBenchPermit& p) {
    if (!p.valid_at(f.now_ns) || r.mode != Mode::Lqr)
        return {};
    impl_->observe(f, s, r, true, false, &p);
    return impl_->compute(f, s, r);
}

const lqr14::NormalFrame* BoardController::normal14() const noexcept {
    return impl_->normal14.command.phase != lqr14::Phase::Invalid ? &impl_->normal14 : nullptr;
}

bool BoardController::read_shadow_input(int64_t now_ns, lqr14::Input& input) const noexcept {
    const auto& b = *impl_;
    if (b.observed_ns != now_ns || !normal14())
        return false;
    input = b.normal14.input;
    return true;
}

const BoardDiagnostics& BoardController::diagnostics() const {
    return impl_->diagnostic;
}

bool BoardController::waiting() const {
    return impl_->waiting_;
}

std::optional<float> BoardController::take_length_reset() {
    auto result = impl_->length_reset;
    impl_->length_reset.reset();
    return result;
}
}
