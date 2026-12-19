// 以独立板端参考实现对照控制算法数值。
#include "control/portable_board/air_detection.hpp"
#include "control/portable_board/fallen_detection.hpp"
#include "control/portable_board/fallen_process.hpp"
#include "control/portable_board/jump_process.hpp"
#include "control/portable_board/stair_process.hpp"
#include "control/portable_board/leg_balance.hpp"
#include "control/portable_board/slip.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <set>
extern const machine_cfg_t* const Reference_machine;
extern air_detection_t Reference_air_detection;
extern fallen_detection_t Reference_fallen_detection;
void Reference_Air_Detection_Reset(air_detection_t*);
void Reference_Air_Detection_Update(air_detection_t*, const air_input_t*);
void Reference_Fallen_Process_Init(fallen_process_ctx_t*);
uint8_t Reference_Fallen_Process_Update(fallen_process_ctx_t*,
                                        const imu_state_t*,
                                        const leg_state_t*,
                                        const leg_state_t*,
                                        const leg_compensation_values_t*,
                                        uint8_t,
                                        float,
                                        float,
                                        torque_output_t*);
void Reference_Jump_Process_Init(jump_process_t*);
uint8_t Reference_Jump_Process_Begin(jump_process_t*,
                                     const jump_process_param_t*,
                                     const jump_process_input_t*);
void Reference_Jump_Process_Update(
    jump_process_t*, const jump_process_param_t*, const jump_process_input_t*, float, torque_output_t*);
void Reference_Jump_Process_Complete(jump_process_t*, uint32_t);
void Reference_Stair_Process_Init(stair_process_t*);
uint8_t Reference_Stair_Process_Begin(stair_process_t*,
                                      const stair_process_param_t*,
                                      const stair_process_input_t*);
void Reference_Stair_Process_Update(
    stair_process_t*, const stair_process_param_t*, const stair_process_input_t*, float, torque_output_t*);
void Reference_LQR_Init(lqr_state_t*);
uint8_t Reference_LQR_State_Update(
    lqr_state_t*, const imu_state_t*, const leg_state_t*, const leg_state_t*, const float*);
uint8_t Reference_LQR_Enable_Latch(lqr_state_t*, const rc_command_t*);
uint8_t Reference_LQR_Target_Update(lqr_state_t*, const rc_command_t*);
void Reference_LQR_Control_Update(lqr_state_t*, uint8_t);
void Reference_LQR_Velocity_Apply(lqr_state_t*, float, float);
void Reference_Leg_Balance_Init(leg_balance_t*);
uint8_t Reference_Leg_Balance_Compute(leg_balance_t*,
                                      const lqr_state_t*,
                                      const leg_state_t*,
                                      const leg_state_t*,
                                      const leg_compensation_values_t*,
                                      const lqr_runtime_config_t*,
                                      uint8_t,
                                      float,
                                      torque_output_t*);
void Reference_Roll_Height_Begin_Tick(roll_height_balance_t*, uint8_t, uint8_t);
extern lqr_debug_t Reference_lqr_debug;

namespace {
void check(bool ok, const char* msg) {
    if (!ok)
        throw std::runtime_error(msg);
}

void near(float a, float b, const char* msg) {
    if (!std::isfinite(a) || !std::isfinite(b) ||
        std::abs(a - b) > 2e-6f * std::max({1.0f, std::abs(a), std::abs(b)})) {
        std::cerr << msg << ": " << a << " != " << b << '\n';
        throw std::runtime_error(msg);
    }
}

void torque(const torque_output_t& a, const torque_output_t& b) {
    check(a.valid == b.valid, "torque valid mismatch");
    for (unsigned i = 0; i < 4; ++i) {
        near(a.dm[i], b.dm[i], "hip torque");
        if (a.valid)
            check(std::abs(a.dm[i]) <= 40, "40Nm fixed bound");
    }
    for (unsigned i = 0; i < 2; ++i)
        near(a.dji[i], b.dji[i], "wheel torque");
}

leg_state_t leg() {
    leg_state_t state{};
    Leg_Init(&state);
    state.config = {0.21f, 0.25f, 0};
    state.input = {3.14159265f - 0.4f, 0.4f, 0, 0};
    check(Leg_Solve(&state), "reference pose");
    return state;
}

imu_state_t imu() {
    imu_state_t s{};
    s.quat[0] = 1;
    s.acc_g[2] = -1;
    s.online = s.pitch_world_valid = 1;
    return s;
}

void normal() {
    lqr_state_t a{}, b{};
    leg_balance_t la{}, lb{};
    auto l = leg(), r = l;
    auto im = imu();
    LQR_Init(&a);
    Reference_LQR_Init(&b);
    Leg_Balance_Init(&la);
    Reference_Leg_Balance_Init(&lb);
    rc_command_t command{};
    command.online = 1;
    command.mode.rc_enable = command.mode.engage = 1;
    command.mode.strategy = CTRL_STRATEGY_LQR;
    command.leg_length_target = 0.23f;
    for (unsigned tick = 0; tick < 600; ++tick) {
        const float wheels[] = {0.1f + 0.001f * float(tick % 11), 0.12f};
        im.euler_rad[1] = 0.003f;
        im.gyro_rad_s[1] = 0.002f;
        check(LQR_State_Update(&a, &im, &l, &r, wheels) ==
                  Reference_LQR_State_Update(&b, &im, &l, &r, wheels),
              "LQR source validity");
        LQR_Velocity_Apply(&a, a.ds_raw, 0.001f);
        Reference_LQR_Velocity_Apply(&b, b.ds_raw, 0.001f);
        if (tick == 0) {
            LQR_Enable_Latch(&a, &command);
            Reference_LQR_Enable_Latch(&b, &command);
        }
        command.velocity_target = tick < 200 ? 0 : 0.1f;
        command.yaw_rate_target = tick < 400 ? 0 : 0.4f;
        LQR_Target_Update(&a, &command);
        Reference_LQR_Target_Update(&b, &command);
        LQR_Control_Update(&a, 1);
        Reference_LQR_Control_Update(&b, 1);
        for (unsigned i = 0; i < 10; ++i)
            near(a.x[i], b.x[i], "normal state");
        for (unsigned i = 0; i < 4; ++i)
            near(a.u[i], b.u[i], "normal virtual command");
        leg_compensation_values_t ca{}, cb{};
        Leg_Compensation_Prepare(&ca, &l, &r, &im, LEG_COMP_SPRING | LEG_COMP_GRAVITY);
        cb = ca;
        Roll_Height_Begin_Tick(&la.roll_height, 1, 0);
        Reference_Roll_Height_Begin_Tick(&lb.roll_height, 1, 0);
        torque_output_t ta{}, tb{};
        ta.valid = Leg_Balance_Compute(&la, &a, &l, &r, &ca, &lqr_debug, 1, 0.001f, &ta);
        tb.valid = Reference_Leg_Balance_Compute(&lb, &b, &l, &r, &cb, &Reference_lqr_debug, 1, 0.001f, &tb);
        torque(ta, tb);
    }
}

void air() {
    auto l = leg(), r = l;
    auto im = imu();
    air_input_t input{};
    input.imu = &im;
    input.leg[0] = &l;
    input.leg[1] = &r;
    input.joint_ready = 1;
    air_detection_t a{}, b{};
    Air_Detection_Reset(&a);
    Reference_Air_Detection_Reset(&b);
    bool flight = false, landed = false;
    for (unsigned tick = 0; tick < 650; ++tick) {
        const float desired = tick < 100 ? 100.0f : 0.0f;
        if (tick >= 400) {
            l.output.virtual_leg_length = r.output.virtual_leg_length = 0.19f;
        }
        for (unsigned side = 0; side < 2; ++side) {
            gravity_leg_result_t g{};
            Gravity_Comp_Compute(machine->compensation.gravity,
                                 input.leg[side]->output.virtual_leg_length,
                                 input.leg[side]->output.virtual_leg_angle,
                                 &g);
            Leg_Force_Map_Forward(input.leg[side],
                                  desired - Gas_Spring_Force(input.leg[side]->output.virtual_leg_length) -
                                      0.65f * 9.81f,
                                  g.torque,
                                  input.torque[side]);
        }
        Air_Detection_Update(&a, &input);
        Reference_Air_Detection_Update(&b, &input);
        check(a.valid == b.valid && a.flight == b.flight && a.initialized == b.initialized,
              "AIR phase mismatch");
        near(a.mean_force, b.mean_force, "AIR force");
        flight |= a.flight != 0;
        landed |= flight && a.flight == 0;
    }
    check(flight && landed, "AIR input script did not cover flight and landing");
}

void recovery(bool inverted) {
    auto l = leg(), r = l;
    auto im = imu();
    fallen_process_ctx_t a{}, b{};
    Fallen_Process_Init(&a);
    Reference_Fallen_Process_Init(&b);
    fallen_detection.valid = Reference_fallen_detection.valid = 1;
    fallen_detection.inverted = Reference_fallen_detection.inverted = uint8_t(inverted);
    fallen_detection.upright = Reference_fallen_detection.upright = inverted ? -1.0f : 1.0f;
    std::set<unsigned> phases;
    if (inverted) {
        im.quat[0] = 0;
        im.quat[1] = 1;
        im.pitch_world = 3.0f;
    }
    for (unsigned tick = 0; tick < 1600; ++tick) {
        if (tick) {
            l.output.virtual_leg_length = a.actuator.length_target[0];
            r.output.virtual_leg_length = a.actuator.length_target[1];
            l.output.virtual_leg_angle = a.actuator.angle_target[0];
            r.output.virtual_leg_angle = a.actuator.angle_target[1];
        }
        if (inverted && a.lifecycle.phase == FALLEN_PROCESS_FLIP && a.lifecycle.elapsed > 0.15f) {
            im = imu();
            fallen_detection.inverted = Reference_fallen_detection.inverted = 0;
            fallen_detection.upright = Reference_fallen_detection.upright = 1;
        }
        leg_compensation_values_t comp{};
        Leg_Compensation_Prepare(&comp, &l, &r, &im, LEG_COMP_SPRING | LEG_COMP_GRAVITY_WORLD);
        torque_output_t x{}, y{};
        const auto ra =
            Fallen_Process_Update(&a, &im, &l, &r, &comp, 1, fallen_process_param.angle_rate, 0.001f, &x);
        const auto rb = Reference_Fallen_Process_Update(
            &b, &im, &l, &r, &comp, 1, fallen_process_param.angle_rate, 0.001f, &y);
        check(ra == rb && a.lifecycle.phase == b.lifecycle.phase && a.lifecycle.fault == b.lifecycle.fault,
              "self-rise phase mismatch");
        torque(x, y);
        phases.insert(a.lifecycle.phase);
    }
    check(phases.size() >= 3, "recovery script phase coverage too small");
}

void jump() {
    auto l = leg(), r = l;
    auto cfg = machine->jump.process;
    cfg.confirmed = 1;
    jump_process_t a{}, b{};
    Jump_Process_Init(&a);
    Reference_Jump_Process_Init(&b);
    leg_compensation_values_t comp{};
    auto im = imu();
    jump_process_input_t input{};
    input.leg[0] = &l;
    input.leg[1] = &r;
    input.compensation = &comp;
    input.permit = input.support_valid = input.normal_valid = 1;
    input.static_force[0] = input.static_force[1] = 100;
    input.support[0] = input.support[1] = 100;
    check(Jump_Process_Begin(&a, &cfg, &input) == Reference_Jump_Process_Begin(&b, &cfg, &input),
          "jump begin");
    std::set<unsigned> phases;
    for (unsigned tick = 0; tick < 1500; ++tick) {
        input.now_ms = tick;
        if (a.phase == JUMP_PROCESS_THRUST) {
            l.output.virtual_leg_length = r.output.virtual_leg_length = 0.29f;
            l.output.d_virtual_leg_length = r.output.d_virtual_leg_length = 0.4f;
            input.support[0] = input.support[1] = 0;
        } else {
            l.output.virtual_leg_length = a.length_target[0];
            r.output.virtual_leg_length = a.length_target[1];
            l.output.d_virtual_leg_length = r.output.d_virtual_leg_length = 0;
        }
        if (a.phase == JUMP_PROCESS_FLIGHT && a.elapsed > 0.05f) {
            l.output.virtual_leg_length = r.output.virtual_leg_length = 0.24f;
            l.output.d_virtual_leg_length = r.output.d_virtual_leg_length = -0.6f;
            input.support[0] = input.support[1] = 100;
        }
        Leg_Compensation_Prepare(&comp, &l, &r, &im, LEG_COMP_SPRING | LEG_COMP_GRAVITY);
        torque_output_t x{}, y{};
        x.valid = y.valid = 1;
        Jump_Process_Update(&a, &cfg, &input, 0.001f, &x);
        Reference_Jump_Process_Update(&b, &cfg, &input, 0.001f, &y);
        check(a.phase == b.phase && a.exit_reason == b.exit_reason && a.flags == b.flags,
              "jump phase mismatch");
        torque(x, y);
        phases.insert(a.phase);
        if (a.phase == JUMP_PROCESS_HANDOFF) {
            Jump_Process_Complete(&a, tick);
            Reference_Jump_Process_Complete(&b, tick);
            break;
        }
    }
    check(phases.count(JUMP_PROCESS_THRUST) && phases.count(JUMP_PROCESS_FLIGHT) &&
              phases.count(JUMP_PROCESS_LAND) && phases.count(JUMP_PROCESS_HANDOFF),
          "jump script did not cover thrust/flight/landing/handoff");
}
}

int main() {
    try {
        check(machine->lqr.pd.leg_len[0].kp == Reference_machine->lqr.pd.leg_len[0].kp &&
                  machine->hip.dm_trq_max == 54 && Reference_machine->hip.dm_trq_max == 40 &&
                  machine->hip.dm_trq_clamp == 40 && Reference_machine->hip.dm_trq_clamp == 40,
              "reference config");
        normal();
        std::cout << "PASS current-board differential normal LQR/4-state axial/compensation\n";
        air();
        std::cout << "PASS current-board differential AIR/landing\n";
        recovery(false);
        recovery(true);
        std::cout << "PASS current-board differential self-rise/inverted recovery\n";
        jump();
        std::cout << "PASS current-board differential full jump lifecycle\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
