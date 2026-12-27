#pragma once
#include "lqr_balance.hpp"
#include "pid.hpp"
#include "torque_output.hpp"
#include "leg_compensation.hpp"

// 同一控制实例的长度参考、横滚和高度低通、支撑前馈与当拍虚拟力。
struct leg_balance_t {
    robot_pid_t leg_len[2], roll; // 仅腾空预接触
    ramp_t length_ramp[2];
    float length_ref_rate[2];
    uint8_t length_ref_ready;
    lpf_t lpf_omg_roll, lpf_height_rate;
    float base_force[2], height_trim;
    uint8_t height_valid;
    float F[2], Tp[2];
    float wheel[2]; // 本拍交给跳跃过程的轮矩，N·m
    compensation_debug_t compensation;
    uint8_t air_release;
};

void Leg_Balance_Init(leg_balance_t* lb);
void Leg_Balance_Reset(leg_balance_t* lb);
void Leg_Height_Reset(leg_balance_t* lb);
// 按左右腿几何生成高度、参考及轴力前馈。不修改实测腿长。
uint8_t Leg_Normal_Reference(leg_balance_t* lb, lqr_state_t* st,
                             const leg_state_t* left, const leg_state_t* right, float dt);
// 腾空时轮矩为零，预接触时恢复长度 PD，Tp 为已限幅的两侧摆矩 N·m。
uint8_t Leg_Air_Output(leg_balance_t* lb, const lqr_state_t* st,
                       const leg_state_t* left, const leg_state_t* right,
                       const leg_compensation_values_t* values, const float Tp[2], float dt,
                       torque_output_t* torque);
