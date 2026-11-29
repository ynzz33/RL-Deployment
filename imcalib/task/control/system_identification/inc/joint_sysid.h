#ifndef JOINT_SYSID_H
#define JOINT_SYSID_H

#include "robot_control.h"
#include "torque_output.h"

typedef struct {
    float target_length[2]; /* 左/右绝对目标腿长m。 */
    uint32_t point; /* 组内零基0~9，目标取SYSID_GAS_GROUP；回程保持9。 */
    volatile uint32_t phase; /* 0待机/1前录/2起点/3目标保持/5完成保持/6失败/7点间过渡/8回程/9首点准备。 */
    float target_angle[2], actual_angle[2]; /* rad，初段平滑到0后整轮固定0。 */
    float target_length_speed; /* 无弹簧扫描目标m/s，负收正伸。 */
    float swing_speed_target, swing_travel; /* 摆角模式：目标rad/s、累计净转角rad。 */
    uint32_t stable_elapsed_ms; /* 连续合格且新鲜的采集累计ms，满1000推进。 */
    uint8_t within_tolerance, collecting, saturated;
    uint32_t reason; /* 1许可/2反馈或电机状态失效/6映射/7机械范围；不再用原因5发送退出。 */
    uint32_t trial;
    uint32_t elapsed_ms;
    uint32_t stage_elapsed_ms; /* 当前过渡或保持阶段的已过时间。 */
    float integral_force[2]; /* 左/右轴向积分力N；退出/失败时清零。 */
    volatile uint32_t send_fail_streak; /* 仅诊断连续提交失败次数，不触发退出；成功/禁用/新试次清零。 */
} joint_sysid_debug_t;
extern joint_sysid_debug_t joint_sysid_debug;

/* 使能许可、辨识计算及最终输出共用；原始CAN位仍保留在日志。 */
uint8_t Joint_Sysid_Motor_Valid(void);
uint32_t Joint_Sysid_Qualified_Fault(uint32_t raw_fault, ctrl_strategy_t strategy);

void Joint_Sysid_Update_Mode(const control_frame_t *frame, ctrl_strategy_t strategy);
void Joint_Sysid_Update(const control_frame_t *frame, torque_output_t *torque);
void Joint_Sysid_Record(const control_frame_t *frame,
                        const torque_output_t *requested,
                        const torque_output_t *applied);

#endif
