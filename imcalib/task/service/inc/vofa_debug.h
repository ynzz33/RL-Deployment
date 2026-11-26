#ifndef VOFA_DEBUG_H
#define VOFA_DEBUG_H
#include "control_frame.h"
/* 在1ms执行拍输出后取同一control_frame；不重算控制或物理映射。 */
void Vofa_Debug_Send(const control_frame_t *frame);
#endif
