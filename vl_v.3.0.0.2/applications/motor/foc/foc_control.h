/**
 *******************************************************************************
 * @file  foc_control.h
 * @brief L5 控制层（20kHz 采样帧回调宿主）
 *******************************************************************************
 */

#ifndef FOC_CONTROL_H
#define FOC_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#include "cfg_motor.h"
#define FOC_CONTROL_POLE_PAIRS   CFG_MOTOR_POLE_PAIRS

void Foc_Control_Init(void);
void Foc_Control_Enable(void);
void Foc_Control_Disable(void);
uint8_t Foc_Control_IsEnabled(void);
void Foc_Control_ResetStats(void);
void Foc_Control_Step(void);

/*=============================================================================
 * Watch 观测量
 *=============================================================================*/
extern volatile uint32_t g_dbg_cnt_at_isr;
extern volatile uint32_t g_fc_isr_cnt;
extern volatile uint32_t g_fc_isr_dt_max_us;
extern volatile uint32_t g_fc_isr_dt_min_us;
extern volatile uint32_t g_fc_isr_dt_last_us;

extern volatile uint32_t g_dwt_isr_last_cyc;
extern volatile uint32_t g_dwt_isr_min_cyc;
extern volatile uint32_t g_dwt_isr_max_cyc;
extern volatile uint32_t g_dwt_isr_avg_cyc;
extern volatile uint32_t g_dwt_isr_win_cnt;

extern volatile int32_t  g_fc_enc_count;
extern volatile int32_t  g_fc_enc_delta;
extern volatile float    g_fc_enc_mech_deg;
extern volatile float    g_fc_enc_elec_deg;
extern volatile float    g_fc_enc_speed_rpm;

extern volatile float    g_fc_id;
extern volatile float    g_fc_iq;

extern volatile float    g_fc_i_total;
extern volatile float    g_fc_iu;
extern volatile float    g_fc_iv;
extern volatile float    g_fc_iw;
extern volatile float    g_fc_vbus;

extern volatile uint32_t g_fc_sample_seq;

/* Mode 3 对齐期间：1 = ISR 不碰 PWM，由对齐状态机完全控制输出 */
extern volatile uint8_t  g_align_active;

/*=============================================================================
 * 20kHz 控制链诊断标志（临时）
 * 各节点只置位；app_main 每 1s 取走并打印一次，然后清零。
 *===========================================================================*/
#define FOC_DIAG_ISR_ENTER      (1u << 0)
#define FOC_DIAG_ADC_SAMPLE     (1u << 1)
#define FOC_DIAG_PROC_DONE      (1u << 2)
#define FOC_DIAG_RUN_STEP       (1u << 3)
#define FOC_DIAG_MODE_IF        (1u << 4)
#define FOC_DIAG_MODE_CURRENT   (1u << 5)
#define FOC_DIAG_MODE_SPEED     (1u << 6)
#define FOC_DIAG_MODE_POSITION  (1u << 7)
#define FOC_DIAG_CUR_STEP       (1u << 8)
#define FOC_DIAG_CUR_WARMUP     (1u << 9)
#define FOC_DIAG_CUR_ACTIVE     (1u << 10)
#define FOC_DIAG_CUR_REF_NZ     (1u << 11)
#define FOC_DIAG_SPD_TASK       (1u << 12)
#define FOC_DIAG_SPD_ACTIVE     (1u << 13)
#define FOC_DIAG_POS_TASK       (1u << 14)
#define FOC_DIAG_POS_ACTIVE     (1u << 15)
#define FOC_DIAG_OUT_RESUME     (1u << 16)
#define FOC_DIAG_SVPWM          (1u << 17)
#define FOC_DIAG_DUTY           (1u << 18)
#define FOC_DIAG_PROC_BUSY      (1u << 19)
#define FOC_DIAG_ISR_OVERRUN    (1u << 20)

extern volatile uint32_t g_foc_diag_flags;

/* 读取并清零，供主循环 1s 消费 */
uint32_t foc_diag_take(void);

/* 打印并清零（内部调用 foc_diag_take） */
void foc_diag_report(void);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CONTROL_H */
