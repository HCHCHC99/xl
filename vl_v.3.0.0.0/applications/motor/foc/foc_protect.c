/**
 *******************************************************************************
 * @file  foc_protect.c
 * @brief 过流保护层实现（两层窗口 + 恢复状态机）
 *
 *        TRIP   : 电流 < i_recover_a 持续 recover_delay_ms -> 自动 NORMAL
 *        LATCHED: 电流 < i_recover_a 持续 FP_LATCH_AUTO_RECOVER_MS -> 自动 NORMAL
 *                 （保留 trip_cnt 做诊断）
 *******************************************************************************
 */

#include "foc_protect.h"
#include "core/foc_output.h"
#include "core/foc_run.h"
#include "core/foc_output.h"
#include "foc_control.h"

#include <rtthread.h>

#include <math.h>
#include <string.h>
#include <stddef.h>

/*=============================================================================
 * 环形缓冲区（单生产者 20kHz / 单消费者 1ms，无锁）
 *=============================================================================*/
static volatile float    s_fast_buf[FP_FAST_LEN];
static volatile uint32_t s_fast_head = 0u;
static volatile float    s_slow_buf[FP_SLOW_LEN];
static volatile uint32_t s_slow_head = 0u;

/*=============================================================================
 * 内部状态
 *=============================================================================*/
static FocProtectCfg_t s_cfg;
static volatile uint8_t s_enabled   = 0u;
static uint32_t         s_init_ms   = 0u;

static uint16_t s_slow_confirm_cnt = 0u;
static uint16_t s_recover_cnt      = 0u;

#if (FP_LATCH_AUTO_RECOVER_MS > 0u)
static uint16_t s_latched_recover_cnt = 0u;
#endif

/*=============================================================================
 * 观测量
 *=============================================================================*/
volatile fp_state_t g_fp_state    = FP_STATE_NORMAL;
volatile uint32_t   g_fp_fault    = FOC_FAULT_NONE;
volatile float      g_fp_fast_max = 0.0f;
volatile float      g_fp_slow_avg = 0.0f;
volatile uint32_t   g_fp_trip_cnt = 0u;

static void Foc_Protect_Trip(uint32_t fault);

/* 【2026-12-03】Trip 的日志延后到 app_main 线程打印。
 * 原因：Foc_Protect_Trip 运行在 timer 线程（1ms 软定时器回调），
 *       在里面调 rt_kprintf 会让"保护动作"依赖控制台状态；
 *       移到普通线程后，即使控制台/串口异常，Trip 本身也只是一次内存写入。 */
static volatile uint8_t  s_trip_log_pending = 0u;
static volatile uint32_t s_trip_log_fault   = 0u;
static volatile uint32_t s_trip_log_cnt     = 0u;
static volatile int32_t  s_trip_log_iu      = 0;
static volatile int32_t  s_trip_log_iv      = 0;
static volatile int32_t  s_trip_log_iw      = 0;
static volatile int32_t  s_trip_log_state   = 0;
static void Foc_Protect_RecoverTask(void);
static void Foc_Protect_LoadCfgFromMacros(FocProtectCfg_t *cfg);

static void Foc_Protect_LoadCfgFromMacros(FocProtectCfg_t *cfg)
{
    if (cfg == NULL) return;

    cfg->i_fast_trip_a    = FP_I_FAST_TRIP_A;
    cfg->i_slow_trip_a    = FP_I_SLOW_TRIP_A;
    cfg->i_recover_a      = FP_I_RECOVER_A;
    cfg->slow_confirm_ms  = FP_SLOW_CONFIRM_MS;
    cfg->recover_delay_ms = FP_RECOVER_DELAY_MS;
    cfg->latch_after_trips= (uint8_t)FP_LATCH_AFTER_TRIPS;
}

void Foc_Protect_GetDefaultCfg(FocProtectCfg_t *cfg)
{
    Foc_Protect_LoadCfgFromMacros(cfg);
}

void Foc_Protect_Init(const FocProtectCfg_t *cfg)
{
    if (cfg != NULL) {
        s_cfg = *cfg;
    } else {
        Foc_Protect_LoadCfgFromMacros(&s_cfg);
    }

    memset((void *)s_fast_buf, 0, sizeof(s_fast_buf));
    memset((void *)s_slow_buf, 0, sizeof(s_slow_buf));
    s_fast_head = 0u;
    s_slow_head = 0u;

    s_slow_confirm_cnt = 0u;
    s_recover_cnt      = 0u;
#if (FP_LATCH_AUTO_RECOVER_MS > 0u)
    s_latched_recover_cnt = 0u;
#endif

    g_fp_state    = FP_STATE_NORMAL;
    g_fp_fault    = FOC_FAULT_NONE;
    g_fp_fast_max = 0.0f;
    g_fp_slow_avg = 0.0f;
    g_fp_trip_cnt = 0u;

    s_init_ms = rt_tick_get_millisecond();
    s_enabled = 0u;   /* 启动屏蔽 FP_STARTUP_BLANK_MS 后自动使能 */

    rt_kprintf("[FP] init: fast_x100=%ldA slow_x100=%ldA rec_x100=%ldA "
               "confirm=%ums latch=%u auto_rec=%ums\r\n",
               (long)(s_cfg.i_fast_trip_a * 100.0f),
               (long)(s_cfg.i_slow_trip_a * 100.0f),
               (long)(s_cfg.i_recover_a   * 100.0f),
               (unsigned)s_cfg.slow_confirm_ms,
               (unsigned)s_cfg.latch_after_trips,
               (unsigned)FP_LATCH_AUTO_RECOVER_MS);
}

void Foc_Protect_Enable(void)  { s_enabled = 1u; }
void Foc_Protect_Disable(void) { s_enabled = 0u; }

/*=============================================================================
 * 20kHz：只搬运
 *=============================================================================*/
void Foc_Protect_PushIsr(float iu, float iv, float iw)
{
    float a, b, c, imax;

    a = fabsf(iu);
    b = fabsf(iv);
    c = fabsf(iw);
    imax = a;
    if (b > imax) imax = b;
    if (c > imax) imax = c;

    s_fast_buf[s_fast_head & (FP_FAST_LEN - 1u)] = imax;
    s_fast_head++;

    s_slow_buf[s_slow_head & (FP_SLOW_LEN - 1u)] = imax;
    s_slow_head++;
}

/*=============================================================================
 * 触发动作：复用 IDLE 全低机制
 *=============================================================================*/
static void Foc_Protect_Trip(uint32_t fault)
{
    /* 用 SafeStop（全低 + 抱闸）而不是只 AllLow：执行器可能因为 s_out_state
     * 已是 ALL_LOW 而跳过 IDLE 拍的静态输出（例如 focmode 12/13 阻塞流程期间），
     * 这里保证 trip 一定把桥臂落到全低且抱闸（Phase 4 审计 M1/L1）。 */
    Foc_Output_SafeStop();
    Foc_Run_SetMode(FOC_RUN_IDLE);

    g_fp_fault |= fault;
    g_fp_trip_cnt++;

    if (g_fp_trip_cnt >= (uint32_t)s_cfg.latch_after_trips) {
        g_fp_state = FP_STATE_LATCHED;
    } else {
        g_fp_state = FP_STATE_TRIP;
    }

    s_slow_confirm_cnt = 0u;
    s_recover_cnt      = 0u;
#if (FP_LATCH_AUTO_RECOVER_MS > 0u)
    s_latched_recover_cnt = 0u;
#endif

    /* 只记录，不打印（详见文件头 s_trip_log_* 的说明） */
    s_trip_log_fault   = g_fp_fault;
    s_trip_log_cnt     = g_fp_trip_cnt;
    s_trip_log_state   = (int32_t)g_fp_state;
    s_trip_log_iu      = (int32_t)(g_fc_iu * 100.0f);
    s_trip_log_iv      = (int32_t)(g_fc_iv * 100.0f);
    s_trip_log_iw      = (int32_t)(g_fc_iw * 100.0f);
    s_trip_log_pending = 1u;
}

/*=============================================================================
 * 恢复任务（TRIP）
 *=============================================================================*/
static void Foc_Protect_RecoverTask(void)
{
    float a, b, c, imax;

    if (g_fp_state != FP_STATE_TRIP) {
        return;
    }

    a = fabsf(g_fc_iu);
    b = fabsf(g_fc_iv);
    c = fabsf(g_fc_iw);
    imax = a;
    if (b > imax) imax = b;
    if (c > imax) imax = c;

    if (imax < s_cfg.i_recover_a) {
        if (++s_recover_cnt >= s_cfg.recover_delay_ms) {
            s_recover_cnt = 0u;
            g_fp_fault    = FOC_FAULT_NONE;
            g_fp_state    = FP_STATE_NORMAL;
            rt_kprintf("[FP] recover -> NORMAL (trip_cnt=%lu kept)\r\n",
                       (unsigned long)g_fp_trip_cnt);
        }
    } else {
        s_recover_cnt = 0u;
    }
}

#if (FP_LATCH_AUTO_RECOVER_MS > 0u)
static void Foc_Protect_LatchedRecoverTask(void)
{
    float a, b, c, imax;

    a = fabsf(g_fc_iu);
    b = fabsf(g_fc_iv);
    c = fabsf(g_fc_iw);
    imax = a;
    if (b > imax) imax = b;
    if (c > imax) imax = c;

    if (imax < s_cfg.i_recover_a) {
        if (++s_latched_recover_cnt >= FP_LATCH_AUTO_RECOVER_MS) {
            s_latched_recover_cnt = 0u;
            s_slow_confirm_cnt    = 0u;
            s_recover_cnt         = 0u;
            g_fp_fault            = FOC_FAULT_NONE;
            g_fp_state            = FP_STATE_NORMAL;
            rt_kprintf("[FP] LATCHED auto recover -> NORMAL (trip_cnt=%lu kept)\r\n",
                       (unsigned long)g_fp_trip_cnt);
        }
    } else {
        s_latched_recover_cnt = 0u;
    }
}
#endif /* FP_LATCH_AUTO_RECOVER_MS > 0u */

/*=============================================================================
 * 1ms 集中判断
 *=============================================================================*/
void Foc_Protect_Task1ms(void)
{
    uint32_t i, idx;
    float    fast_max = 0.0f;
    float    slow_sum = 0.0f;
    float    slow_avg;

    if (!s_enabled) {
        if ((rt_tick_get_millisecond() - s_init_ms) >= FP_STARTUP_BLANK_MS) {
            s_enabled = 1u;
        } else {
            return;
        }
    }

    if (g_fp_state == FP_STATE_LATCHED) {
#if (FP_LATCH_AUTO_RECOVER_MS > 0u)
        Foc_Protect_LatchedRecoverTask();
#endif
        return;
    }

    /* 快层：最近 FP_FAST_LEN 点峰值 */
    for (i = 0u; i < FP_FAST_LEN; i++) {
        idx = (s_fast_head - 1u - i) & (FP_FAST_LEN - 1u);
        if (s_fast_buf[idx] > fast_max) {
            fast_max = s_fast_buf[idx];
        }
    }
    g_fp_fast_max = fast_max;

    if (g_fp_state == FP_STATE_NORMAL) {
        if (fast_max > s_cfg.i_fast_trip_a) {
            Foc_Protect_Trip(FOC_FAULT_OC_FAST);
            return;
        }
    }

    /* 慢层：最近 FP_SLOW_LEN 点平均 */
    for (i = 0u; i < FP_SLOW_LEN; i++) {
        idx = (s_slow_head - 1u - i) & (FP_SLOW_LEN - 1u);
        slow_sum += s_slow_buf[idx];
    }
    slow_avg = slow_sum / (float)FP_SLOW_LEN;
    g_fp_slow_avg = slow_avg;

    if (g_fp_state == FP_STATE_NORMAL) {
        if (slow_avg > s_cfg.i_slow_trip_a) {
            if (++s_slow_confirm_cnt >= s_cfg.slow_confirm_ms) {
                s_slow_confirm_cnt = 0u;
                Foc_Protect_Trip(FOC_FAULT_OC_SLOW);
                return;
            }
        } else {
            s_slow_confirm_cnt = 0u;
        }
    }

    Foc_Protect_RecoverTask();
}

/*=============================================================================
 * 手动复位
 *=============================================================================*/
/* 【2026-12-03】把延后的 Trip 日志打出来。由 app_main 的 50ms 循环调用。 */
void Foc_Protect_LogPoll(void)
{
    if (s_trip_log_pending == 0u) {
        return;
    }
    s_trip_log_pending = 0u;

    rt_kprintf("[FP] TRIP fault=0x%08lX cnt=%lu state=%d "
               "iu_x100=%ld iv_x100=%ld iw_x100=%ld\r\n",
               (unsigned long)s_trip_log_fault, (unsigned long)s_trip_log_cnt,
               (int)s_trip_log_state,
               (long)s_trip_log_iu, (long)s_trip_log_iv, (long)s_trip_log_iw);
}

void Foc_Protect_ClearFault(void)
{
    s_slow_confirm_cnt = 0u;
    s_recover_cnt      = 0u;
#if (FP_LATCH_AUTO_RECOVER_MS > 0u)
    s_latched_recover_cnt = 0u;
#endif

    g_fp_fault    = FOC_FAULT_NONE;
    g_fp_trip_cnt = 0u;
    g_fp_state    = FP_STATE_NORMAL;

    rt_kprintf("[FP] manual clear -> NORMAL\r\n");
}
