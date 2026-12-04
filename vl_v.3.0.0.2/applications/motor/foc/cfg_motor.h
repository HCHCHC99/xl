/*=============================================================================
 * cfg_motor.h  —  FOC 电机参数（按 foc_xl_v.2.0.1）
 *=============================================================================*/

#ifndef CFG_MOTOR_H
#define CFG_MOTOR_H

#include "cfg_sampling.h"

/* 电机极对数随采样板型：
 *   板型 0（新板）：4 对极
 *   板型 1/2     ：10 对极
 */
#if (CFG_SAMPLING_BOARD_IU_SENSOR == 0)
#define CFG_MOTOR_POLE_PAIRS     4u
#else
#define CFG_MOTOR_POLE_PAIRS     10u
#endif

/* ABZ 编码器 CPR 随采样板型：
 *   板型 0（新板）：电机一圈 8192 计数（2048 线 × 4）
 *   板型 1/2     ：电机一圈 4096 计数（1024 线 × 4）
 * 注意：这里的“计数”是 TMRA 正交 x4 后的计数，不是 A 相脉冲数。 */
#if (CFG_SAMPLING_BOARD_IU_SENSOR == 0)
#define CFG_ENCODER_LINES        1024u
#else
#define CFG_ENCODER_LINES        1024u
#endif
#define CFG_ENCODER_CPR          (CFG_ENCODER_LINES * 4u)

#endif /* CFG_MOTOR_H */
