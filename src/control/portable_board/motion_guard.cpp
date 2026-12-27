#include "motion_guard.hpp"
#include <cmath>

uint8_t Motion_Guard_Budget(motion_guard_t* state,
                            const motion_guard_param_t* param,
                            const motion_guard_input_t* input) {
    if (!param->enabled) {
        *state = {};
        return 1u;
    }
    const float length = fmaxf(fmaxf(input->length[0], input->length[1]), input->length_target);
    const float height = length + input->height_offset;
    const float budget = 9.81f * input->track * param->budget_fraction / (2.0f * height);
    const float rate = fminf(input->yaw_max, budget / fmaxf(fabsf(input->velocity), 0.05f));
    if (!std::isfinite(height) || height <= 0 || !std::isfinite(budget) || budget <= 0 ||
        !std::isfinite(input->velocity * input->yaw_rate) || !std::isfinite(rate) || rate < 0) {
        *state = {};
        return 0u;
    }
    // 收紧立即生效，放宽保持原变化率。航向增益比由同拍联合表计算。
    state->yaw_limit = state->valid ? fminf(rate, state->yaw_limit + param->release_rate * input->dt) : rate;
    state->valid = true;
    return 1u;
}
