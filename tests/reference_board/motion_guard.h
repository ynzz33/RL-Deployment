#ifndef MOTION_GUARD_H
#define MOTION_GUARD_H
#include <stdint.h>
typedef struct {
    uint8_t enabled;
    float budget_fraction; /* 试用预算倍率，非物理标定 */
    float release_rate; /* 允许偏航参考上限放宽速率rad/s² */
} motion_guard_param_t;
#endif
