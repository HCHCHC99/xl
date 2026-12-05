/**
 *******************************************************************************
 * @file  foc_protect.h
 * @brief 过流保护层（两层窗口 + 恢复状态机）
 *
 *        20kHz 只搬运（PushIsr 写环形缓冲），1ms 集中判断（Task1ms）
 *******************************************************************************
 */

#ifndef FOC_PROTECT_H
#define FOC_PROTECT_H

#include <stdint.h>
#include <stdbool.h>

#include "../../config/protect_cfg.h"
#include "../../protect/protect_bits.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 缓冲区长度：按 MAX 静态分配，运行期长度在 cfg.fast_win/slow_win */
#define FP_FAST_LEN             PRT_FOC_OC_FAST_WIN_DEF
#define FP_SLOW_LEN             PRT_FOC_OC_SLOW_WIN_DEF
#define FP_FAST_MAX             PRT_FOC_OC_FAST_WIN_MAX
#define FP_SLOW_MAX             PRT_FOC_OC_SLOW_WIN_MAX

/* 快层：短时冲击，窗口内峰值超限即触发
 * 判据 = 三相相电流 |iu|/|iv|/|iw| 的瞬时最大值（不是母线电流、不是 RMS） */
#define FP_I_FAST_TRIP_A        PRT_FOC_OC_FAST_PH_A

/* 慢层：持续过载，窗口平均超限 + 连续确认 */
#define FP_I_SLOW_TRIP_A        PRT_FOC_OC_SLOW_PH_A
#define FP_SLOW_CONFIRM_MS      PRT_FOC_OC_SLOW_CONFIRM_MS

/* 恢复 */
#define FP_I_RECOVER_A          PRT_FOC_OC_RECOVER_PH_A
#define FP_RECOVER_DELAY_MS     PRT_FOC_OC_RECOVER_MS

/* 锁存 */
#define FP_LATCH_AFTER_TRIPS    PRT_FOC_OC_LATCH_TRIPS

/* LATCHED 自动恢复：0 = 必须手动清故障 */
#define FP_LATCH_AUTO_RECOVER_MS   PRT_FOC_OC_LATCH_RECOVER_MS

/* 启动屏蔽：上电后前 N ms 不判断 */
#define FP_STARTUP_BLANK_MS     PRT_FOC_OC_BLANK_MS

/* 故障码（位掩码） */
#define FOC_FAULT_NONE          0x00000000UL
#define FOC_FAULT_OC_FAST       0x00000001UL
#define FOC_FAULT_OC_SLOW       0x00000002UL
#define FOC_FAULT_OV            0x00000010UL
#define FOC_FAULT_UV            0x00000020UL
#define FOC_FAULT_OT            0x00000040UL

typedef enum {
    FP_STATE_NORMAL  = 0,
    FP_STATE_TRIP    = 1,
    FP_STATE_LATCHED = 2,
} fp_state_t;

typedef struct {
    float    i_fast_trip_a;
    float    i_slow_trip_a;
    float    i_recover_a;
    uint16_t slow_confirm_ms;
    uint16_t recover_delay_ms;
    uint8_t  latch_after_trips;
    uint16_t fast_win;          /* 运行期窗口点数（<= FP_FAST_MAX） */
    uint16_t slow_win;          /* 运行期窗口点数（<= FP_SLOW_MAX） */
} FocProtectCfg_t;

void Foc_Protect_GetDefaultCfg(FocProtectCfg_t *cfg);
void Foc_Protect_Init(const FocProtectCfg_t *cfg);
void Foc_Protect_ApplyCfg(void);   /* P4：慢区改值后热更新（不清故障） */
void Foc_Protect_Enable(void);
void Foc_Protect_Disable(void);
void Foc_Protect_PushIsr(float iu, float iv, float iw);
void Foc_Protect_Task1ms(void);
void Foc_Protect_ClearFault(void);
void Foc_Protect_LogPoll(void);   /* Trip 日志延后打印，由 app_main 50ms 调用 */

extern volatile fp_state_t g_fp_state;
extern volatile uint32_t   g_fp_fault;
extern volatile float      g_fp_fast_max;
extern volatile float      g_fp_slow_avg;
extern volatile uint32_t   g_fp_trip_cnt;

#ifdef __cplusplus
}
#endif

#endif /* FOC_PROTECT_H */
