#ifndef VOFA_DEBUG_H
#define VOFA_DEBUG_H
#include "control_frame.h"
/* 后台临界区读取控制帧及诊断缓存；不保证所有字段属于同一执行拍。 */
const control_frame_t *Vofa_Control_Frame(void);
void Vofa_Debug_Send(const control_frame_t *frame);
#endif
