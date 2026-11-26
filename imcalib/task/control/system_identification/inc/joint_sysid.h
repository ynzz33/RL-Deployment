#ifndef JOINT_SYSID_H
#define JOINT_SYSID_H

#include "robot_control.h"
#include "torque_output.h"

typedef struct {
    float target_length[2]; /* 左/右绝对目标腿长m，摆矩为零。 */
    uint32_t point; /* 0初始，1主标定目标，2回程0.33m。 */
    volatile uint32_t phase; /* 0待机/1前录/2起点/3主目标保持/5返回结束保持/6失败/7去程/8回程。 */
    uint32_t reason; /* 1许可/2反馈或电机状态失效/6映射/7机械范围；不再用原因5发送退出。 */
    uint32_t trial;
    uint32_t elapsed_ms;
    uint32_t stage_elapsed_ms; /* 当前过渡或保持阶段的已过时间。 */
    float integral_force[2]; /* 左/右轴向积分力N；退出/失败时清零。 */
    volatile uint32_t send_fail_streak; /* 仅诊断连续提交失败次数，不触发退出；成功/禁用/新试次清零。 */
} joint_sysid_debug_t;
extern joint_sysid_debug_t joint_sysid_debug;

/* 使能许可、辨识计算及最终输出共用；原始CAN位仍保留在日志。 */
uint32_t Joint_Sysid_Qualified_Fault(uint32_t raw_fault, ctrl_strategy_t strategy);

void Joint_Sysid_Update_Mode(const control_frame_t *frame, ctrl_strategy_t strategy);
void Joint_Sysid_Update(const control_frame_t *frame, torque_output_t *torque);
void Joint_Sysid_Record(const control_frame_t *frame,
                        const torque_output_t *requested,
                        const torque_output_t *applied);

#endif
