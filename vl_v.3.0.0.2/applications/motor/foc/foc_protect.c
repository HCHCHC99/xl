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
#include "foc_control.h"
#include "proc/foc_proc.h"
#include "../../bsp/bsp_brake.h"
#include "../../config/sys_config.h"   /* P3：保护参数从慢区加载 */

#include <rtthread.h>
#include <rthw.h>          /* rt_hw_interrupt_disable/enable 原型 */

#include <math.h>
#include <string.h>
#include <stddef.h>

/*=============================================================================
 * 环形缓冲区（单生产者 20kHz / 单消费者 1ms，无锁）
 *=============================================================================*/
static volatile float    s_fast_buf[FP_FAST_MAX];
static volatile uint32_t s_fast_head = 0u;
static volatile float    s_slow_buf[FP_SLOW_MAX];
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

/* ---- P2 统一故障位 ---- */
static volatile uint32_t s_protect_bits   = 0u;
static volatile uint32_t s_protect_logged = 0u;
static volatile uint8_t  s_protect_last   = 0xFFu;
static volatile int32_t  s_protect_detail[32];
static volatile uint8_t  s_mode_stop_pending = 0u;
static volatile uint8_t  s_protect_stop_cnt = 0u;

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

/* P3：sys_config 覆盖，读不到/非法则回退 PRT_* 默认 */
static uint16_t prot_cfg_u16(uint16_t id, uint16_t def)
{
    int32_t v = 0;

    if ((sys_config_get_i32(id, &v) == 0) && (v > 0)) {
        return (uint16_t)v;
    }
    return def;
}

/* OC 跳闸阈值允许 0（t_protect 台架模拟用）：
 * 不能用 prot_cfg_u16，否则 0 会被当成无效值回退默认 60/50A。 */
static uint16_t prot_cfg_u16_allow0(uint16_t id, uint16_t def)
{
    int32_t v = 0;

    if ((sys_config_get_i32(id, &v) == 0) && (v >= 0) && (v <= 0xFFFF)) {
        return (uint16_t)v;
    }
    return def;
}

static void Foc_Protect_LoadCfgFromMacros(FocProtectCfg_t *cfg)
{
    uint16_t x100;

    if (cfg == NULL) return;

    x100 = prot_cfg_u16_allow0(CFG_ID_PROT_OC_FAST_A_X100,
                               (uint16_t)(FP_I_FAST_TRIP_A * 100.0f));
    cfg->i_fast_trip_a = (float)x100 / 100.0f;

    x100 = prot_cfg_u16_allow0(CFG_ID_PROT_OC_SLOW_A_X100,
                               (uint16_t)(FP_I_SLOW_TRIP_A * 100.0f));
    cfg->i_slow_trip_a = (float)x100 / 100.0f;

    x100 = prot_cfg_u16(CFG_ID_PROT_OC_RECOVER_A_X100,
                        (uint16_t)(FP_I_RECOVER_A * 100.0f));
    cfg->i_recover_a = (float)x100 / 100.0f;

    cfg->slow_confirm_ms  = prot_cfg_u16(CFG_ID_PROT_OC_SLOW_CONFIRM_MS,
                                         (uint16_t)FP_SLOW_CONFIRM_MS);
    cfg->recover_delay_ms = prot_cfg_u16(CFG_ID_PROT_OC_RECOVER_MS,
                                         (uint16_t)FP_RECOVER_DELAY_MS);
    cfg->latch_after_trips= (uint8_t)prot_cfg_u16(CFG_ID_PROT_OC_LATCH_TRIPS,
                                                  (uint16_t)FP_LATCH_AFTER_TRIPS);
    cfg->fast_win = prot_cfg_u16(CFG_ID_PROT_OC_FAST_WIN, (uint16_t)FP_FAST_LEN);
    cfg->slow_win = prot_cfg_u16(CFG_ID_PROT_OC_SLOW_WIN, (uint16_t)FP_SLOW_LEN);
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

    /* 窗口长度合法性：0/越界回默认；快层不得大于慢层 */
    if ((s_cfg.fast_win < 1u) || (s_cfg.fast_win > FP_FAST_MAX)) {
        s_cfg.fast_win = FP_FAST_LEN;
    }
    if ((s_cfg.slow_win < 1u) || (s_cfg.slow_win > FP_SLOW_MAX)) {
        s_cfg.slow_win = FP_SLOW_LEN;
    }
    if (s_cfg.fast_win > s_cfg.slow_win) {
        s_cfg.fast_win = s_cfg.slow_win;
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

    s_protect_bits   = 0u;
    s_protect_logged = 0u;
    s_protect_last   = 0xFFu;
    s_mode_stop_pending = 0u;
    memset((void *)s_protect_detail, 0, sizeof(s_protect_detail));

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
    rt_kprintf("[PRT] cfg: fast_win=%u slow_win=%u (max %u/%u)\r\n",
               (unsigned)s_cfg.fast_win,
               (unsigned)s_cfg.slow_win,
               (unsigned)FP_FAST_MAX,
               (unsigned)FP_SLOW_MAX);
}

/* P4：sys_config 改动后的运行期热更新。
 * 只换阈值/窗口并清确认计数，不动故障状态、不动使能与已采样缓冲。 */
void Foc_Protect_ApplyCfg(void)
{
    FocProtectCfg_t cfg;

    Foc_Protect_LoadCfgFromMacros(&cfg);

    if ((cfg.fast_win < 1u) || (cfg.fast_win > FP_FAST_MAX)) {
        cfg.fast_win = FP_FAST_LEN;
    }
    if ((cfg.slow_win < 1u) || (cfg.slow_win > FP_SLOW_MAX)) {
        cfg.slow_win = FP_SLOW_LEN;
    }
    if (cfg.fast_win > cfg.slow_win) {
        cfg.fast_win = cfg.slow_win;
    }

    /* 仅线程侧读写 s_cfg：用调度锁避免 MSH 改一半时 1ms 任务读走 */
    rt_enter_critical();
    s_cfg = cfg;
    s_slow_confirm_cnt = 0u;
    s_recover_cnt      = 0u;
#if (FP_LATCH_AUTO_RECOVER_MS > 0u)
    s_latched_recover_cnt = 0u;
#endif
    rt_exit_critical();

    {
        int32_t fx = (int32_t)(cfg.i_fast_trip_a * 100.0f + 0.5f);
        int32_t sx = (int32_t)(cfg.i_slow_trip_a * 100.0f + 0.5f);
        int32_t rx = (int32_t)(cfg.i_recover_a   * 100.0f + 0.5f);

        rt_kprintf("[PRT] cfg applied: fast=%ld.%02ldA win=%u slow=%ld.%02ldA win=%u"
                   " confirm=%ums rec=%ld.%02ldA/%ums\r\n",
                   (long)(fx / 100), (long)(fx % 100), (unsigned)cfg.fast_win,
                   (long)(sx / 100), (long)(sx % 100), (unsigned)cfg.slow_win,
                   (unsigned)cfg.slow_confirm_ms,
                   (long)(rx / 100), (long)(rx % 100),
                   (unsigned)cfg.recover_delay_ms);
    }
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

    s_fast_buf[s_fast_head & (FP_FAST_MAX - 1u)] = imax;
    s_fast_head++;

    s_slow_buf[s_slow_head & (FP_SLOW_MAX - 1u)] = imax;
    s_slow_head++;
}

/*=============================================================================
 * P2 统一故障位 / 停机原语
 *=============================================================================*/
const char *Protect_BitName(uint8_t bit)
{
    switch (bit) {
    case 0:  return "OC_FAST";
    case 1:  return "OC_SLOW";
    case 2:  return "STALL_OC";
    case 3:  return "STALL_LOW_RPM";
    case 4:  return "CAL_OC";
    case 8:  return "LIMIT_LEFT";
    case 9:  return "LIMIT_RIGHT";
    case 10: return "ZERO_STOP";
    case 11: return "STOP_TIMEOUT";
    case 12: return "BRAKE_FAULT";
    case 13: return "ENCODER_FAULT";
    case 14: return "FOC_MODE_LOST";
    case 16: return "UV_EMERGENCY";
    case 17: return "COMM_FAULT";
    case 18: return "VEHICLE_FAULT";
    case 19: return "VALVE_FAULT_UP";
    case 20: return "VALVE_FAULT_DOWN";
    case 21: return "LIFT_SENSOR_FAULT";
    case 22: return "LIFT_LIMIT_UPPER";
    case 23: return "LIFT_LIMIT_LOWER";
    case 24: return "SEQ_TIMEOUT";
    case 25: return "SEQ_ABORT_FAULT";
    case 26: return "SEQ_ABORT_MANUAL";
    case 27: return "ACC_OFF_STOP";
    case 31: return "OTHER";
    default: return "?";
    }
}

static const char *protect_layer(uint8_t bit)
{
    if (bit < 8u)  return "L1";
    if (bit < 16u) return "L2";
    return "L3";
}

static uint8_t protect_set_bit_ex(uint32_t fault_mask, int32_t detail)
{
    rt_base_t level;
    uint32_t old;
    uint32_t new_bits;
    uint32_t tmp;
    uint8_t  bit;
    uint8_t  ret;

    if (fault_mask == 0u) {
        return 0u;
    }

    level = rt_hw_interrupt_disable();
    old      = s_protect_bits;
    new_bits = fault_mask & ~old;
    s_protect_bits = old | fault_mask;

    ret = (new_bits != 0u) ? 1u : 0u;
    if (ret != 0u) {
        if (s_protect_stop_cnt < 0xFFu) {
            s_protect_stop_cnt++;
        }
    }
    tmp = new_bits;
    while (tmp != 0u) {
        bit = (uint8_t)__builtin_ctz(tmp);
        s_protect_last = bit;
        s_protect_detail[bit] = detail;
        tmp &= ~(1UL << bit);
    }
    rt_hw_interrupt_enable(level);

    return ret;
}

void Protect_EmergencyStop(uint32_t fault_mask, int32_t detail)
{
    Foc_Output_SafeStop();
    hw_brake_emergency_lock(&g_swing_brake);

    /* Foc_Run_SetMode 内部会停环/打印，不能进 20kHz ISR */
    if (rt_interrupt_get_nest() == 0u) {
        Foc_Run_SetMode(FOC_RUN_IDLE);
    } else {
        s_mode_stop_pending = 1u;
    }

    (void)protect_set_bit_ex(fault_mask, detail);
}

uint8_t Protect_SetBit(uint32_t fault_mask)
{
    return protect_set_bit_ex(fault_mask, 0);
}

void Protect_ClearBits(uint32_t fault_mask)
{
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    s_protect_bits   &= ~fault_mask;
    s_protect_logged &= ~fault_mask;
    if ((s_protect_last < 32u) &&
        ((fault_mask & (1UL << s_protect_last)) != 0u)) {
        s_protect_last = 0xFFu;
    }
    rt_hw_interrupt_enable(level);
}

uint32_t Protect_GetBits(void)
{
    return s_protect_bits;
}

uint8_t Protect_GetLastFault(void)
{
    return s_protect_last;
}

uint8_t Protect_GetStopCount(void)
{
    return s_protect_stop_cnt;
}

void Protect_LogPoll(void)
{
    rt_base_t level;
    uint32_t bits;
    uint32_t new_bits;
    uint32_t tmp;
    uint8_t  bit;

    level = rt_hw_interrupt_disable();
    bits     = s_protect_bits;
    new_bits = bits & ~s_protect_logged;
    s_protect_logged |= bits;
    rt_hw_interrupt_enable(level);

    tmp = new_bits;
    while (tmp != 0u) {
        bit = (uint8_t)__builtin_ctz(tmp);
        rt_kprintf("[PRT] bit=%u name=%s layer=%s detail=%ld\r\n",
                   (unsigned)bit,
                   Protect_BitName(bit),
                   protect_layer(bit),
                   (long)s_protect_detail[bit]);
        tmp &= ~(1UL << bit);
    }
}

/*=============================================================================
 * 触发动作：统一走 Protect_EmergencyStop
 *=============================================================================*/
static void Foc_Protect_Trip(uint32_t fault)
{
    uint8_t     proc_active;
    int32_t     proc_id = -1;
    uint32_t    mask;

    /* 必须在停机前采样：Foc_Run_SetMode(IDLE) 会 Foc_Proc_Abort 清 busy */
    proc_active = (Foc_Proc_IsBusy() != false) ? 1u : 0u;
    if (proc_active != 0u) {
        proc_id = Foc_Proc_LegacyId(Foc_Proc_GetActive());
    }

    mask = ((fault & FOC_FAULT_OC_FAST) != 0u) ? PRT_F_OC_FAST : PRT_F_OC_SLOW;

    /* 统一动作：SafeStop + 急停抱闸 + 置故障位 */
    Protect_EmergencyStop(mask, proc_id);

    /* 校准/一次性流程中过流：额外标记 */
    if (proc_active != 0u) {
        (void)Protect_SetBit(PRT_F_CAL_OC);
    }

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

    /* ISR 里只置 pending；这里在 1ms 任务补 FOC IDLE */
    if (s_mode_stop_pending != 0u) {
        s_mode_stop_pending = 0u;
        Foc_Run_SetMode(FOC_RUN_IDLE);
    }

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

    /* 快层：最近 s_cfg.fast_win 点峰值 */
    for (i = 0u; i < (uint32_t)s_cfg.fast_win; i++) {
        idx = (s_fast_head - 1u - i) & (FP_FAST_MAX - 1u);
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

    /* 慢层：最近 s_cfg.slow_win 点平均 */
    for (i = 0u; i < (uint32_t)s_cfg.slow_win; i++) {
        idx = (s_slow_head - 1u - i) & (FP_SLOW_MAX - 1u);
        slow_sum += s_slow_buf[idx];
    }
    slow_avg = slow_sum / (float)s_cfg.slow_win;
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
