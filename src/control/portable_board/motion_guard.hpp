#pragma once
#include <stdint.h>

typedef struct {
    uint8_t enabled;
    float budget_fraction; /* 试用预算倍率，非物理标定 */
    float release_rate;    /* 允许偏航参考上限放宽速率rad/s² */
} motion_guard_param_t;

typedef struct {
    float length[2], length_target;
    float velocity, yaw_rate;
    float track, height_offset, yaw_max, dt;
} motion_guard_input_t;

struct motion_guard_t {
    float yaw_limit;
    bool valid;
};

// 以实际腿长、目标高度和车速确定本拍偏航预算 rad/s。
uint8_t Motion_Guard_Budget(motion_guard_t* state,
                            const motion_guard_param_t* param,
                            const motion_guard_input_t* input);
