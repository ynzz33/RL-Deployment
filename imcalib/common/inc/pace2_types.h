#ifndef PACE2_TYPES_H
#define PACE2_TYPES_H
#include <stdint.h>
#define PACE2_LAYOUT_ID 2026120605u /* v5：准备和正式均闭环腿长；272/276为实际左右腿长参考。 */
#define PACE2_PAYLOAD_BYTES 336u
enum { PACE2_F_PD=1u, PACE2_F_VALID=2u, PACE2_F_READY=4u, PACE2_F_WAIT=8u,
       PACE2_F_BLOCKED=16u, PACE2_F_EXIT=32u, PACE2_F_TX_OK=64u,
       PACE2_F_FORWARD=128u, PACE2_F_PREPARING=256u };
typedef struct {
    uint64_t control_ns, rx_ns[4], tx_begin_ns[4], tx_end_ns[4];
    uint32_t trial, segment, elapsed_us, flags, fault, reason, saturated, dt_us, completed_mask;
    uint8_t phase, dataset, band, axis, tx_status[4], error[4];
    int8_t sign[4];
    float target[4], q[4], dq[4], raw_nm[4], request_nm[4], feedback_nm[4];
    float wheel_nm[2], geometry[4], length_reference[2], auxiliary_nm[4], quat[4];
    float kp, kd; /* 实际本拍控制增益；正式20/1、准备60/2、纯补偿过渡0/0。 */
} pace2_sample_t;
#endif
