// 十四态平衡的轮腿运动学、姿态和公共参考。位置误差由驻车状态单独维护。
#include "lqr_balance.hpp"
#include "robot/config/board_parameters.hpp"
#include "robot/estimation/kinematics/math_utils.h"

#include <math.h>
#include <string.h>

#define LQR_GRAVITY 9.81f

/*
 * 世界系腿角平衡点偏移：CKP用LQR_OFF_WBR按腿长给目标，不是固定0。
 * 本机5001实测静止中点随腿长移动，固定0会把腿角调偏。
 */
static void LQR_Offset_Eval(const float len[2], float off[3]) {
    float lL = clampf(len[0], 0.15f, 0.31f);
    float lR = clampf(len[1], 0.15f, 0.31f);
    /* 5001静止中点：0.155m≈-0.027、0.219m≈+0.005(左)；0.148m≈-0.028、0.215m≈+0.014(右)。 */
    off[0] = 0.500f * lL - 0.1045f;
    off[1] = 0.627f * lR - 0.1208f;
    off[2] = 0.0f;
}

/*
 * IMU 轴索引 — 台架第一步必须确认
 * 手法: 手把机头缓慢抬起/压下, 看 pitch 与角速度哪个分量响应最大、符号是否符合
 * 下列索引属于现有安装映射；发现疑点先由作者台架确认，不依据注释直接改轴或符号。
 */
#define LQR_IMU_PITCH_IDX ATTITUDE_ROLL
#define LQR_IMU_ROLL_IDX ATTITUDE_PITCH
#define LQR_IMU_YAW_IDX ATTITUDE_YAW
#define LQR_IMU_GYRO_PITCH 1u
#define LQR_IMU_GYRO_ROLL 0u
#define LQR_IMU_GYRO_YAW 2u

void LQR_Init(lqr_state_t* st) {
    memset(st, 0, sizeof(*st));
    LPF_Init(&st->lpf_omg_pitch, machine->lqr.filter.lpf_alpha[0]);
    LPF_Init(&st->lpf_omg_yaw, machine->lqr.filter.lpf_alpha[1]);
}

/* 前向加速度: 四元数把机体加速度转到世界系, 去重力, 投影到车头水平方向 */
static float LQR_Accel_Forward(const imu_state_t* imu) {
    float q0;
    float q1;
    float q2;
    float q3;
    float r00;
    float r01;
    float r02;
    float r10;
    float r11;
    float r12;
    float wx;
    float wy;
    float norm;
    q0 = imu->quat[0];
    q1 = imu->quat[1];
    q2 = imu->quat[2];
    q3 = imu->quat[3];
    r00 = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    r01 = 2.0f * (q1 * q2 - q0 * q3);
    r02 = 2.0f * (q1 * q3 + q0 * q2);
    r10 = 2.0f * (q1 * q2 + q0 * q3);
    r11 = 1.0f - 2.0f * (q1 * q1 + q3 * q3);
    r12 = 2.0f * (q2 * q3 - q0 * q1);

    /* 世界系水平分量 (重力只在 z, 水平不用减) */
    wx = r00 * imu->acc_g[0] - r01 * imu->acc_g[1] - r02 * imu->acc_g[2];
    wy = r10 * imu->acc_g[0] - r11 * imu->acc_g[1] - r12 * imu->acc_g[2];
    /* 车头方向 = 机体 x 轴在水平面的投影 */
    norm = sqrtf(r00 * r00 + r10 * r10);
    if (norm < 1.0e-3f) {
        return 0.0f;
    }
    return (wx * r00 + wy * r10) / norm * LQR_GRAVITY;
}

/*
 * 投入时建立位置/朝向基准并读取公共腿长；腿几何由执行层检查。
 * 允许从较短实测腿长撑起；目标只按现有机械范围裁剪，K求值仍在表范围取边界，不伪造实测长度。
 */
void LQR_Enable_Latch(lqr_state_t* st, const rc_command_t* cmd) {
    st->leg_length_target[0] =
        clampf(cmd->leg_length_target, machine->leg.leg_len_min, machine->leg.leg_len_max);
    st->leg_length_target[1] = st->leg_length_target[0];
    st->yaw_target = st->x[LQR_X_PHI]; /* 朝向锁当前 */
    st->target[LQR_X_S] = 0.0f;
    st->x[LQR_X_S] = 0.0f;
}

/*
 * 将统一遥控命令变成速度/偏航及最终腿长目标。
 * RC只限制公共拨轮范围；LQR在此按现有机械范围裁剪腿长，不回写公共命令。
 */
uint8_t LQR_Reference_Update(lqr_state_t* st, const rc_command_t* cmd) {
    float off[3];

    if (!cmd->online) {
        return 0u;
    }
    LQR_Offset_Eval(st->len, off);
    st->target[LQR_X_S] = 0.0f;
    st->target[LQR_X_DS] = cmd->velocity_target;
    /* 转向保持朝向 */
    if (cmd->yaw_rate_target != 0.0f) {
        st->yaw_target = st->x[LQR_X_PHI];
    }
    st->target[LQR_X_PHI] = st->yaw_target;
    st->target[LQR_X_DPHI] = cmd->yaw_rate_target;
    st->target[LQR_X_THL] = machine->lqr.reference.leg_trim[0] + (st->air_control ? 0.0f : off[0]);
    st->target[LQR_X_DTHL] = 0.0f;
    st->target[LQR_X_THR] = machine->lqr.reference.leg_trim[1] + (st->air_control ? 0.0f : off[1]);
    st->target[LQR_X_DTHR] = 0.0f;
    st->target[LQR_X_THB] = machine->lqr.reference.pitch_trim + (st->air_control ? 0.0f : off[2]);
    st->target[LQR_X_DTHB] = 0.0f;

    st->leg_length_target[0] =
        clampf(cmd->leg_length_target, machine->leg.leg_len_min, machine->leg.leg_len_max);
    st->leg_length_target[1] = st->leg_length_target[0];
    return 1u;
}

uint8_t LQR_State_Update(lqr_state_t* st,
                         const imu_state_t* imu,
                         const leg_state_t* leg_l,
                         const leg_state_t* leg_r,
                         const float wheel_vel[2]) {
    float pitch;
    float omg_pitch;
    float whl[2];
    float vel[2];

    st->valid = 0u;
    if (!imu->online || !leg_l->output.valid || !leg_r->output.valid) {
        return 0u;
    }

    st->len[0] = leg_l->output.virtual_leg_length;
    st->len[1] = leg_r->output.virtual_leg_length;

    pitch = imu->euler_rad[LQR_IMU_PITCH_IDX];
    omg_pitch = LPF_Update(&st->lpf_omg_pitch, imu->gyro_rad_s[LQR_IMU_GYRO_PITCH]);
    st->roll = imu->euler_rad[LQR_IMU_ROLL_IDX];
    st->roll_rate = imu->gyro_rad_s[LQR_IMU_GYRO_ROLL];

    /* 前摆正，转世界系 */
    st->x[LQR_X_THL] = leg_l->output.virtual_leg_angle - pitch;
    st->x[LQR_X_DTHL] = leg_l->output.d_virtual_leg_angle - omg_pitch;
    st->x[LQR_X_THR] = leg_r->output.virtual_leg_angle - pitch;
    st->x[LQR_X_DTHR] = leg_r->output.d_virtual_leg_angle - omg_pitch;
    st->x[LQR_X_THB] = pitch;
    st->x[LQR_X_DTHB] = omg_pitch;
    st->x[LQR_X_PHI] = imu->euler_rad[LQR_IMU_YAW_IDX];
    st->x[LQR_X_DPHI] = LPF_Update(&st->lpf_omg_yaw, imu->gyro_rad_s[LQR_IMU_GYRO_YAW]);

    /* 轮子相对地面角速度: 反馈已扣减速比, 再补偿腿摆与俯仰 (俯仰项符号 A/B, 见 LQR_PLAN §六 ①e) */
    whl[0] = wheel_vel[0] - leg_l->output.d_virtual_leg_angle - omg_pitch;
    whl[1] = wheel_vel[1] - leg_r->output.d_virtual_leg_angle - omg_pitch;

    /* 机体水平速度: 轮心线速度 + 摆杆摆动 + 摆杆伸缩 */
    vel[0] = whl[0] * machine->wheel.wheel_r -
             leg_l->output.virtual_leg_length * st->x[LQR_X_DTHL] * cosf(st->x[LQR_X_THL]) -
             leg_l->output.d_virtual_leg_length * sinf(st->x[LQR_X_THL]);
    vel[1] = whl[1] * machine->wheel.wheel_r -
             leg_r->output.virtual_leg_length * st->x[LQR_X_DTHR] * cosf(st->x[LQR_X_THR]) -
             leg_r->output.d_virtual_leg_length * sinf(st->x[LQR_X_THR]);
    /* 组装速度观测，融合由执行任务调用slip模块。 */
    st->ds_raw = (vel[0] + vel[1]) * 0.5f;
    st->a_fwd = LQR_Accel_Forward(imu);
    if (!isfinite(st->ds_raw) || !isfinite(st->a_fwd)) {
        return 0u;
    }
    st->valid = 1u;
    return st->valid;
}
