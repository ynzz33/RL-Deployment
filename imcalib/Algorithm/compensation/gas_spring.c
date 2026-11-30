/*
 * 按实测虚拟腿长求实体气弹簧轴向力，并映射成四髋抵消力矩。
 * 实体力保留原模型供AIR估力；新车拟合等效负载仅用于delta_dm命令补偿。
 */

#include "gas_spring.h"
#include "machine_config.h"
#include "../../../Drivers/CMSIS/DSP/Include/arm_math.h"
#include <math.h>
#include <string.h>

/* Leg3 同机模型，输出伸腿力 N */

static float Spring_Force(const machine_spring_cfg_t *model, float L0)
{
    float sqrt_tmp1;
    float theta;

    L0 = fminf(fmaxf(L0, model->len_min), model->len_max);
    theta = acosf((model->bar_sum_sq - L0 * L0) / model->bar_prod2);
    arm_sqrt_f32(fmaxf(model->anchor_sum_sq - model->anchor_prod2 * arm_cos_f32(theta - model->phase), 0.0F), &sqrt_tmp1);
    return model->force_n * (model->numerator_scale * arm_sin_f32(theta - model->phase) * L0 / fmaxf(model->denominator_scale * arm_sin_f32(theta) * sqrt_tmp1, 1.0E-6F));
}

/* 实体弹簧力 */
float Gas_Spring_Force(float L0)
{
    return machine->compensation.spring != NULL ? Spring_Force(machine->compensation.spring, L0) : 0.0f;
}

/* 2026-11-29有簧稳态数据按新零点重算，伸收点等权线性拟合。
 * 返回电机需提供的等效轴向力N；包含摩擦和重力，并非实体弹簧力。
 * 暂按80%试验，左右共用，待实车反馈后调整。 */
static float Spring_Fitted_Motor_Force(float length)
{
    if (!isfinite(length)) { return NAN; }
    length = fminf(fmaxf(length, 0.1495f), 0.3416f);
    return 0.8f * (-146.74409687f - 268.89456544f * (length - 0.235f));
}

/* 按左右实测腿长求实体伸腿力N；仅编译开启补偿时再映射四髋抵消力矩N·m。 */
void Gas_Spring_Prepare(const leg_state_t *left, const leg_state_t *right, gas_spring_result_t *result)
{
    const leg_state_t *leg[2] = {left, right};
  
    memset(result, 0, sizeof(*result));
    if (machine->compensation.spring != NULL)
    {
        for (uint8_t side = 0u; side < 2u; side++)
        {
            result->force[side] = Gas_Spring_Force(leg[side]->output.virtual_leg_length);
            if (!isfinite(result->force[side]))
            {
                return;
            }
#if GAS_SPRING_COMP_ENABLE
            if (!Leg_Force_Map_Forward(leg[side], Spring_Fitted_Motor_Force(leg[side]->output.virtual_leg_length), 0.0f, &result->delta_dm[side * 2u]) || !isfinite(result->delta_dm[side * 2u]) || !isfinite(result->delta_dm[side * 2u + 1u]))
            {
                return;
            }
#endif
        }
    }
    result->valid = 1u;
}

