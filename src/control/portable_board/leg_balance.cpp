#include "leg_balance.hpp"
#include "robot/config/board_parameters.hpp"
#include <math.h>
#include <string.h>

void Leg_Height_Reset(leg_balance_t* lb) {
    lb->height_valid = 0;
    lb->height_trim = 0;
    LPF_Init(&lb->lpf_omg_roll, machine->lqr.filter.lpf_alpha[2]);
    LPF_Init(&lb->lpf_height_rate, machine->lqr.filter.lpf_alpha[3]);
}

/* PD实例仅供非NORMAL调用；正常模式不使用。 */
void Leg_Balance_Init(leg_balance_t* lb) {
    memset(lb, 0, sizeof(*lb));

    for (uint8_t i = 0u; i < 2u; i++) {
        PID_struct_init(&lb->leg_len[i],
                        POSITION_PID,
                        machine->lqr.pd.leg_len[i].max_output,
                        0.0f,
                        machine->lqr.pd.leg_len[i].kp,
                        0.0f,
                        machine->lqr.pd.leg_len[i].kd * MACHINE_LQR_DT);
    }
    PID_struct_init(&lb->roll,
                    POSITION_PID,
                    machine->lqr.pd.roll.max_output,
                    0.0f,
                    machine->lqr.pd.roll.kp,
                    0.0f,
                    machine->lqr.pd.roll.kd * MACHINE_LQR_DT);
    Leg_Height_Reset(lb);
}

/*
 * 清非NORMAL PD历史、高度滤波、力/摆矩、补偿和轨迹斜坡，保留配置。
 * 进入/退出轴向释放都会调用；退出时下一拍从实测重新播种给定。
 */
void Leg_Balance_Reset(leg_balance_t* lb) {
    robot_pid_t* pid[3];

    pid[0] = &lb->leg_len[0];
    pid[1] = &lb->leg_len[1];
    pid[2] = &lb->roll;
    for (uint8_t i = 0u; i < 3u; i++) {
        memset(pid[i]->err, 0, sizeof(pid[i]->err));
        pid[i]->pout = 0.0f;
        pid[i]->iout = 0.0f;
        pid[i]->dout = 0.0f;
        pid[i]->position_mode_output = 0.0f;
        pid[i]->vel_err = 0.0f;
    }
    memset(lb->F, 0, sizeof(lb->F));
    memset(lb->Tp, 0, sizeof(lb->Tp));
    memset(lb->wheel, 0, sizeof(lb->wheel));
    memset(&lb->compensation, 0, sizeof(lb->compensation));
    memset(lb->length_ramp, 0, sizeof(lb->length_ramp));
    memset(lb->length_ref_rate, 0, sizeof(lb->length_ref_rate));
    lb->length_ref_ready = 0u;
    lb->air_release = 0u;
    Leg_Height_Reset(lb);
}

/* NORMAL参考：速度/加速度有界，离散制动距离避免到位时强行切断速度。
 * 目标中途反向时先减速；不拿实测噪声重置每拍参考，也不改公共Ramp函数。
 */
static float Normal_Length_Target_Update(
    ramp_t* ramp, float* velocity, float target, float speed_max, float accel_max, float dt) {
    float error;
    float dv;
    float brake_speed;
    float wanted;
    float next_velocity;
    if (!isfinite(target)) {
        return NAN;
    }
    error = target - ramp->out;
    dv = accel_max * dt;
    brake_speed = sqrtf(2.0f * accel_max * fabsf(error) + 0.25f * dv * dv) - 0.5f * dv;
    wanted = copysignf(fminf(speed_max, brake_speed), error);
    next_velocity = clampf(wanted, *velocity - dv, *velocity + dv);
    if (fabsf(error) <= dv * dt && fabsf(error / dt - *velocity) <= dv) {
        next_velocity = error / dt;
        ramp->out = target;
    } else {
        ramp->out += next_velocity * dt;
    }
    *velocity = next_velocity;
    ramp->rate = speed_max;
    return ramp->out;
}

uint8_t Leg_Normal_Reference(leg_balance_t* lb, lqr_state_t* st,
                             const leg_state_t* left, const leg_state_t* right, float dt) {
    if (lb->air_release)
        Leg_Balance_Reset(lb);
    const float* length = st->len;
    for (uint8_t i = 0u; i < 2u; ++i) {
        if (!lb->length_ref_ready) {
            Ramp_Reset(&lb->length_ramp[i], length[i]);
            lb->length_ref_rate[i] = 0.0f;
        } else {
            const float next = Normal_Length_Target_Update(&lb->length_ramp[i],
                                                           &lb->length_ref_rate[i],
                                                           st->leg_length_target[i],
                                                           machine->rc.len_rate,
                                                           machine->lqr.roll_height.length_ref_accel_max,
                                                           dt);
            if (!isfinite(next) || !isfinite(lb->length_ref_rate[i]))
                return 0u;
        }
    }
    lb->length_ref_ready = 1u;
    const float height = 0.5f * (length[0] + length[1]) + machine->lqr.turn_comp.height_offset;
    const float turn = machine->lqr.turn_comp.gain * machine->lqr.turn_comp.mass * height * st->ds_kf *
                       st->x[LQR_X_DPHI] / machine->lqr.turn_comp.track;
    const leg_state_t* legs[2] = {left, right};
    float projection = 0, velocity = 0, target = 0, rate = 0;
    for (unsigned i = 0; i < 2; ++i) {
        const unsigned j = i == 0 ? LQR_X_THL : LQR_X_THR;
        const float ct = cosf(st->x[j]);
        projection += length[i] * ct;
        velocity += legs[i]->output.d_virtual_leg_length * ct - length[i] * sinf(st->x[j]) * st->x[j + 1];
        const float ref = cosf(st->target[j]);
        target += lb->length_ramp[i].out * ref;
        rate += lb->length_ref_rate[i] * ref;
    }
    const float cr = cosf(st->roll);
    const float dh = 0.5f * (cr * velocity - sinf(st->roll) * st->roll_rate * projection);
    st->x[LQR_X_ROLL] = st->roll;
    st->x[LQR_X_DROLL] = LPF_Update(&lb->lpf_omg_roll, st->roll_rate);
    st->x[LQR_X_HEIGHT] = 0.5f * cr * projection;
    st->x[LQR_X_DHEIGHT] = LPF_Update(&lb->lpf_height_rate, dh);
    st->target[LQR_X_ROLL] = st->target[LQR_X_DROLL] = 0;
    st->target[LQR_X_HEIGHT] = 0.5f * target;
    st->target[LQR_X_DHEIGHT] = 0.5f * rate;
    if (!isfinite(st->x[LQR_X_HEIGHT]) || !isfinite(dh) || !isfinite(target) || !isfinite(rate)) {
        Leg_Height_Reset(lb);
        return 0u;
    }
    lb->height_trim = 0;
    if (MACHINE_HEIGHT_TRIM_ENABLE) {
        const float fraction = clampf((st->target[LQR_X_HEIGHT] - 0.14f) / (0.33f - 0.14f), 0.0f, 1.0f);
        lb->height_trim = MACHINE_HEIGHT_TRIM_LOW_N + fraction * (MACHINE_HEIGHT_TRIM_HIGH_N - MACHINE_HEIGHT_TRIM_LOW_N);
    }
    for (unsigned i = 0; i < 2; ++i)
        lb->base_force[i] = machine->lqr.roll_height.support_force[i] + lb->height_trim + (i == 0 ? -turn : turn);
    lb->height_valid = 1;
    return 1u;
}

uint8_t Leg_Air_Output(leg_balance_t* lb, const lqr_state_t* st,
                       const leg_state_t* left, const leg_state_t* right,
                       const leg_compensation_values_t* values, const float Tp[2], float dt,
                       torque_output_t* torque) {
    if (lb->air_release != st->air_release) {
        Leg_Balance_Reset(lb);
        lb->air_release = st->air_release;
    }
    lb->length_ref_ready = 0;
    const leg_state_t* legs[2] = {left, right};
    float base[4]{};
    if (!st->air_release)
        PID_PD_Velocity_Update(&lb->roll, st->roll, 0.0f, st->roll_rate);
    for (unsigned i = 0; i < 2; ++i) {
        lb->F[i] = 0;
        lb->Tp[i] = Tp[i];
        lb->length_ref_rate[i] = 0;
        if (!st->air_release) {
            const float ref = Ramp_Target_Update(&lb->length_ramp[i], st->len[i], st->leg_length_target[i],
                                                 machine->rc.len_rate, dt);
            if (!isfinite(ref))
                return 0u;
            PID_PD_Velocity_Update(&lb->leg_len[i], st->len[i], ref, legs[i]->output.d_virtual_leg_length);
            lb->F[i] = lb->leg_len[i].position_mode_output + (i == 0 ? 1.f : -1.f) * lb->roll.position_mode_output +
                       machine->lqr.roll_height.support_force[i];
        }
        if (!Leg_Force_Map_Forward(legs[i], lb->F[i], Tp[i], base + 2 * i))
            return 0u;
        lb->wheel[i] = torque->dji[i] = 0;
    }
    if (!Leg_Compensation_Apply_Mode(&values->spring, &values->gravity, base, machine->hip.dm_trq_clamp,
                                     !st->air_release, torque->dm, &lb->compensation))
        return 0u;
    return 1u;
}
