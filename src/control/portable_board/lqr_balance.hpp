#pragma once
#include <stdint.h>
#include "rc_types.hpp"
#include "imu_state.hpp"
#include "robot/estimation/kinematics/leg_solver.h"
#include "simple-function.hpp"

// 联合表的状态顺序，角度 rad、位移 m，速度按秒。
enum {
    LQR_X_S = 0, /* 前进位移 m */
    LQR_X_DS,    /* 前进速度 m/s */
    LQR_X_PHI,   /* 偏航角 rad */
    LQR_X_DPHI,  /* 偏航角速度 rad/s */
    LQR_X_THL,   /* 左腿前摆角 rad */
    LQR_X_DTHL,  /* 左腿摆角速度 rad/s */
    LQR_X_THR,   /* 右腿前摆角 rad */
    LQR_X_DTHR,  /* 右腿摆角速度 rad/s */
    LQR_X_THB,   /* 机体俯仰角 rad */
    LQR_X_DTHB,  /* 机体俯仰角速度 rad/s */
    LQR_X_ROLL,
    LQR_X_DROLL,
    LQR_X_HEIGHT,
    LQR_X_DHEIGHT,
    LQR_X_NUM,
};

struct lqr_state_t {
    float x[LQR_X_NUM], target[LQR_X_NUM];
    float len[2], leg_length_target[2];
    float ds_raw, ds_kf, a_fwd;
    float yaw_target, roll, roll_rate;
    float air_hip_max;
    uint8_t valid, air_control, air_release;
    lpf_t lpf_omg_pitch, lpf_omg_yaw;
};

void LQR_Init(lqr_state_t* st);
void LQR_Enable_Latch(lqr_state_t* st, const rc_command_t* cmd);
uint8_t LQR_Reference_Update(lqr_state_t* st, const rc_command_t* cmd);
uint8_t LQR_State_Update(lqr_state_t* st,
                         const imu_state_t* imu,
                         const leg_state_t* leg_l,
                         const leg_state_t* leg_r,
                         const float wheel_vel[2]);
