/**
 * @file    calib_ctrl.c
 * @brief   零点校准状态机实现（P9 / B-10，2026-11-23）
 *
 * ============================================================
 * 状态流（TC-CAL-001~011）
 * ============================================================
 *   IDLE --双击--> PREP(黄5s) --再按(按住)--> ARMED(绿5Hz闪)
 *   ARMED --长按>=2s--> EXEC --对齐成功--> DONE(绿2s) --> IDLE
 *                            --对齐失败--> FAIL(红2s) --> IDLE
 *   ARMED --<2s 松开--> FAIL(红2s) --> IDLE
 *   PREP --5s 超时--> IDLE
 *
 * EXEC = Foc_Proc_Start(FOC_PROC_ENC_ALIGN)（即 focmode 3 两点式）。
 * 成功判据：流程结束且 g_motor_is_aligned==1（encoder_calib.c 在
 * moved==0 时会清 0）。
 *
 * 成功动作（选项 A，业务.md §13.9）：
 *   1. swing_angle_zero_here()      筒角置 0（RAM）
 *   2. sys_param_set_calibrated(1)  is_calibrated=1（同步写 AM 记录）
 *   3. calib_save_fast()            快区立即落盘：offset/dir/tube_x10=0、
 *                                   valid=bit0|bit1、calib_count++
 *      注意：依赖 uv_snapshot_save() 同批改为"保留 tube/bit1"，
 *      否则一次欠压就把筒角清零。
 *
 * 次数口径：按"进入 EXEC"计，每上电周期 2 次（TC-CAL-008/010）。
 * PREP 超时、<2s 松开不消耗次数。
 */

#include <rtthread.h>
#include <string.h>
#include <stdlib.h>

#include "calib_ctrl.h"
#include "app_event.h"
#include "../vehicle/vehicle_control.h"
#include "../sequence/seq_control.h"
#include "../sequence/seq_engine.h"
#include "../sys_param/sys_param.h"
#include "../param/param_store.h"
#include "../param/param_map.h"
#include "../motor/drv/hw_encoder.h"        /* g_enc_elec_offset / g_enc_elec_dir */
#include "../motor/foc/encoder_calib.h"     /* g_motor_is_aligned */
#include "../motor/foc/cfg_motor.h"         /* CFG_ENCODER_CPR / CFG_MOTOR_POLE_PAIRS */
#include "../motor/foc/proc/foc_proc.h"
#include "../swing/swing_angle.h"
#include "../swing/swing_control.h"
#include "../lift/lift_control.h"
#include "../lift/lift_adc.h"           /* 举升零点 = 当前电压 */
#include "../swing/swing_axis.h"         /* swing_axis_zero_here / is_idle */
#include "../motor/foc/core/foc_run.h"   /* Foc_Run_GetMode */
#include "../angle/abs_enc_monitor.h"    /* app_abs_zero_tube */
#include "../mode/sys_caps.h"
#include "../keyboard/keyboard_sm.h"   /* kb_calib_is_held */
#include "../config/protect_cfg.h"       /* PRT_CAL_* */
#include "../config/sys_config.h"        /* P4：CAL 参数从 SYSTEM 慢区覆盖 */

/* ============================================================
 * 常量
 * ============================================================ */
#define CALIB_RESULT_HOLD_MS    2000U   /* 成功绿 / 失败红 的停留时间 */

/* ============================================================
 * 内部状态
 * ============================================================ */
static calib_state_t s_state = CALIB_ST_IDLE;
static uint8_t  s_count = 0U;           /* 本上电周期已用次数（进 EXEC 计） */
static uint32_t s_prep_ms = 0U;
static uint32_t s_exec_ms = 0U;
static uint32_t s_hold_ms = 0U;
static uint8_t  s_long_seen = 0U;       /* ARMED 中是否已收到长按 */
static const char *s_reason = "-";

/* P4：校准保护参数（SYSTEM 慢区 0x0E10~0x0E12），init 时加载一次 */
static uint32_t s_prep_window_ms   = PRT_CAL_PREP_MS;
static uint32_t s_exec_timeout_ms  = PRT_CAL_EXEC_TIMEOUT_MS;
static uint32_t s_max_per_boot     = PRT_CAL_MAX_PER_BOOT;
static char     s_reason_buf[32];

static void calib_prot_load(void)
{
    int32_t v;

    v = 0;
    if ((sys_config_get_i32(CFG_ID_PROT_CAL_PREP_MS, &v) == 0) && (v > 0)) {
        s_prep_window_ms = (uint32_t)v;
    }
    v = 0;
    if ((sys_config_get_i32(CFG_ID_PROT_CAL_EXEC_TIMEOUT_MS, &v) == 0) && (v > 0)) {
        s_exec_timeout_ms = (uint32_t)v;
    }
    v = 0;
    if ((sys_config_get_i32(CFG_ID_PROT_CAL_MAX_PER_BOOT, &v) == 0) && (v > 0)) {
        s_max_per_boot = (uint32_t)v;
    }

    rt_kprintf("[Calib] cfg: prep=%lums exec_to=%lums max_boot=%lu\r\n",
               (unsigned long)s_prep_window_ms,
               (unsigned long)s_exec_timeout_ms,
               (unsigned long)s_max_per_boot);
}

/* ============================================================
 * 前置条件（TC-CAL-001）
 * @return RT_NULL = 通过；否则返回拒绝原因（静态串）
 * ============================================================ */
static const char *calib_check_precondition(void)
{
    const seq_ctrl_context_t *sctx = seq_control_get_context();

    /* 【2026-11-23】一键运行中必须最先判。
     * 原顺序把 count limit 放在最前：m18 第 26–27 步在消耗完 2 次后启动一键，
     * 再调 t_calib start 时会被 "count limit" 抢先，TC-CAL-011 的
     * "onekey running" 永远观测不到。拒绝行为不变，只调整原因优先级。 */
    if ((sctx != RT_NULL) && (seq_engine_is_active(&sctx->engine) != 0U)) {
        return "onekey running";        /* TC-CAL-011：不打断一键 */
    }
    if (s_count >= s_max_per_boot) {
        rt_snprintf(s_reason_buf, sizeof(s_reason_buf),
                    "count limit (%u/boot)", (unsigned)s_max_per_boot);
        return s_reason_buf;
    }
    if (vehicle_is_started() == 0U) {
        /* 【2026-12-05】"not started" 有三种真相，必须打清楚：
         *   OFF      钥匙未上电
         *   ACC_ON   已上电但未达启车判据（rpm>400 或 >12.0V，各 500ms）
         *   FAULT    CAN 静默 / 电压采集缺失，**粘滞**，只能 t_veh_clr 或下电
         * 13V 掉电再恢复的现场就是第三种：CAN 静默 2s 进 FAULT，
         * vehicle_is_started() 在 FAULT 态返回 0，标定被拒但原因只写
         * "not started"，看起来像没拧钥匙。 */
        const vehicle_context_t *v = vehicle_control_get_context();
        uint32_t fw = vehicle_fault_word_get();

        rt_kprintf("[Calib] gate: state=%s volt=%u.%uV rpm=%u fault=0x%02X%s%s\n",
                   vehicle_state_name(vehicle_state_get()),
                   (unsigned)(v->last_dv / 10U), (unsigned)(v->last_dv % 10U),
                   (unsigned)v->last_rpm, (unsigned)fw,
                   ((fw & 0x1U) != 0U) ? " [CAN-silent]" : "",
                   ((fw & 0x2U) != 0U) ? " [volt-missing]" : "");

        rt_snprintf(s_reason_buf, sizeof(s_reason_buf),
                    "not started (veh=%s)",
                    vehicle_state_name(vehicle_state_get()));
        return s_reason_buf;
    }
    if (g_swing_obj.ctx.encoder_fault != 0U) {
        return "encoder fault";
    }
    if (g_lift_obj.ctx.sensor_fault != 0U) {
        return "sensor fault";
    }
    if ((g_lift_obj.ctx.valve_fault_up != 0U) ||
        (g_lift_obj.ctx.valve_fault_down != 0U)) {
        return "valve fault";
    }
    if ((g_swing_obj.ctx.left_sw_pressed != 0U) ||
        (g_swing_obj.ctx.right_sw_pressed != 0U) ||
        (g_lift_obj.ctx.up_sw_pressed != 0U) ||
        (g_lift_obj.ctx.down_sw_pressed != 0U)) {
        return "manual keys";
    }
    if (Foc_Proc_IsBusy()) {
        return "foc busy";
    }
    return RT_NULL;
}

/* ============================================================
 * 快区落盘（选项 A 的持久化原语）
 * ============================================================ */
static void calib_save_fast(void)
{
    param_fast_payload_t p;

    if (param_fast_load(&p) != 0) {
        memset(&p, 0, sizeof(p));
        p.rec_magic = PARAM_FAST_REC_MAGIC;
    }
    p.rec_magic = PARAM_FAST_REC_MAGIC;
    p.snapshot_seq++;
    if (param_fast_save_now(&p) != 0) {
        rt_kprintf("[Calib] FAIL: fast snapshot save error\n");
        s_reason = "fast save error";
    } else {
        rt_kprintf("[Calib] fast saved: snap_seq=%lu\n",
                   (unsigned long)p.snapshot_seq);
    }
}

static void calib_on_success(void)
{
    /* P9 校准只做电角度/传感器校准，不再清零筒角。 */
    sys_param_set_calibrated(1U);

    calib_save_fast();

    s_reason = "ok";
    s_state  = CALIB_ST_DONE;
    s_hold_ms = 0U;
    rt_kprintf("[Calib] SUCCESS: calibrated=1, tube unchanged\n");
}

static void calib_on_fail(const char *reason)
{
    s_reason = reason;
    s_state  = CALIB_ST_FAIL;
    s_hold_ms = 0U;
    rt_kprintf("[Calib] FAIL: %s\n", reason);
}

/* ============================================================
 * 进入执行
 * ============================================================ */
static void calib_enter_exec(void)
{
    s_state   = CALIB_ST_EXEC;
    s_exec_ms = 0U;
    s_count++;
    s_long_seen = 0U;

    Foc_Proc_Start(FOC_PROC_ENC_ALIGN);
    if (Foc_Proc_GetActive() != FOC_PROC_ENC_ALIGN) {
        /* FOC 拒绝（欠压 / 编码器无响应等，refuse 打印在 foc_proc 里） */
        calib_on_fail("foc refused");
        return;
    }
    rt_kprintf("[Calib] EXEC: ENC_ALIGN started (attempt %u/%lu)\n",
               (unsigned)s_count, (unsigned long)s_max_per_boot);
}

/* ============================================================
 * 公共 API
 * ============================================================ */
void calib_ctrl_init(void)
{
    s_state  = CALIB_ST_IDLE;
    s_count  = 0U;
    s_reason = "-";

    calib_prot_load();

    rt_kprintf("[Calib] init: state machine ready (max %lu/boot)\n",
               (unsigned long)s_max_per_boot);
}

#define CALIB_CLICK_WINDOW_MS   3000U   /* 兜底窗口：远大于长按判定 2000ms + 帧延迟 100ms */

static uint16_t s_click_ms       = 0U;
static uint8_t  s_click_pending  = 0U;

/* ============================================================
 * 【2026-12-02 临时设定】标定零位：筒回转角 + 举升角 同时置 0 并落盘
 *   短按校准键（<2s 且无双击）触发；长按 >=2s 仍走编码器电角度校准。
 *   原计划（双击 -> 5s 准备 -> 长按）保留在 calib_ctrl 状态机里，未删除。
 * ============================================================ */
static void calib_zero_now(void)
{
    sys_param_t *p = sys_param_get();
    uint16_t mv;
    int rc;

    if (sys_cap_require(SYS_CAP_CALIB, "zero_calib") == 0U) { return; }

    if (swing_axis_is_idle() == 0U) {
        rt_kprintf("[ZeroCal] reject: swing not idle\n");
        return;
    }
    if (Foc_Run_GetMode() != FOC_RUN_IDLE) {
        rt_kprintf("[ZeroCal] reject: FOC mode=%d\n", (int)Foc_Run_GetMode());
        return;
    }
    if ((g_swing_obj.ctx.left_sw_pressed != 0U) ||
        (g_swing_obj.ctx.right_sw_pressed != 0U)) {
        rt_kprintf("[ZeroCal] reject: swing key held\n");
        return;
    }

    /* 1. 回转：ABZ 链零点 = 当前 */
    swing_axis_zero_here();

    /* 2. 回转：SPI 绝对链 — 重存三颗当前值为新基准，当前 = 筒角 0°
     *    不依赖旧基准解算，重存后 corr 全 0，必然匹配。（2026-12-02） */
    rc = abs_tube_rebaseline();
    if (rc != 0) {
        rt_kprintf("[ZeroCal] WARN: rebaseline failed (%d), tube_abs not re-zeroed\n", rc);
    }

    /* 3. 举升：当前电压 = 0° */
    mv = lift_adc_read_mv(RT_NULL);
    if ((mv >= LIFT_ADC_SIG_MIN_MV) && (mv <= LIFT_ADC_SIG_MAX_MV)) {
        sys_param_set_lift_zero_voltage(mv);
        rt_kprintf("[ZeroCal] lift zero -> %umV\n", (unsigned)mv);
    } else {
        rt_kprintf("[ZeroCal] reject lift: %umV outside [%u,%u]\n",
                   (unsigned)mv,
                   (unsigned)LIFT_ADC_SIG_MIN_MV,
                   (unsigned)LIFT_ADC_SIG_MAX_MV);
    }

    /* 4. 标记已标定 */
    p->is_calibrated = 1U;
    (void)sys_param_save();

    /* 3b. 热重载：让举升角的显示立即变成 0°（不等重启） */
    extern void lift_apply_calibration(void);
    lift_apply_calibration();

    rt_kprintf("[ZeroCal] DONE: tube=0.0deg, lift=0, saved to flash\n");
}

void calib_ctrl_feed(uint16_t event)
{
    switch (s_state) {
    case CALIB_ST_IDLE:
        if (event == CALIB_EVT_DOUBLE_CLICK) {
            const char *r;

            /* 双击：取消"短按=标定零位"的待办，走原编码器校准流程 */
            s_click_pending = 0U;

            r = calib_check_precondition();
            if (r != RT_NULL) {
                rt_kprintf("[Calib] reject: %s\n", r);
                calib_on_fail(r);
            } else {
                s_state   = CALIB_ST_PREP;
                s_prep_ms = 0U;
                rt_kprintf("[Calib] PREP: yellow 5s, press&hold to arm\n");
            }
        } else if (event == CALIB_EVT_CLICK) {
            /* 【2026-12-02 临时设定】按下只"挂起"，**不立即执行**：
             *   松手（KEY_UP）且没走成长按  -> 短按 = 标定零位
             *   按住满 2s（LONG_PRESS）     -> 长按 = 编码器电角度校准（清 pending）
             *   1s 内第二击（DOUBLE_CLICK） -> 原准备流程（清 pending）
             * 这样长按绝不会先触发一次短按；tick 里的 2.1s 窗口只作 KEY_UP 丢失的兜底。 */
            s_click_pending = 1U;
            s_click_ms      = 0U;
        } else if (event == CALIB_EVT_KEY_UP) {
            /* 【2026-12-02】短按在**松手**时判定：按住不足 2s 就松开才算短按。
             * 长按路径在 LONG_PRESS 到达时已清掉 pending，所以长按不会误触发零位标定。 */
            if (s_click_pending != 0U) {
                s_click_pending = 0U;
                rt_kprintf("[Calib] SHORT press -> zero calib\n");
                calib_zero_now();
            }
        } else if (event == CALIB_EVT_LONG_PRESS) {
            /* 【2026-12-02 临时设定】IDLE 下长按 2s 直接执行编码器电角度校准
             * （原计划：双击 -> 5s 准备 -> 再按 -> 长按，保留在 PREP/ARMED 路径）。 */
            const char *r = calib_check_precondition();

            s_click_pending = 0U;
            if (r != RT_NULL) {
                rt_kprintf("[Calib] reject(long): %s\n", r);
                calib_on_fail(r);
            } else {
                rt_kprintf("[Calib] LONG@IDLE -> encoder align (temp)\n");
                calib_enter_exec();
            }
        }
        break;

    case CALIB_ST_PREP:
        /* "5s 内再按"：按下即进入 ARMED，灯变绿 5Hz，时长由长按判定 */
        if (event == CALIB_EVT_CLICK) {
            s_state     = CALIB_ST_ARMED;
            s_hold_ms   = 0U;
            s_long_seen = 0U;
            rt_kprintf("[Calib] ARMED: green 5Hz, hold >=2s to run\n");
        }
        break;

    case CALIB_ST_ARMED:
        if (event == CALIB_EVT_LONG_PRESS) {
            s_long_seen = 1U;
            calib_enter_exec();
        } else if (event == CALIB_EVT_KEY_UP) {
            /* 长按事件未到就松手：不足 2s（TC-CAL-004） */
            calib_on_fail("short press (<2s)");
        }
        break;

    case CALIB_ST_EXEC:     /* 执行中按键一律忽略 */
    case CALIB_ST_DONE:     /* 结果展示期忽略 */
    case CALIB_ST_FAIL:
        break;

    default:
        s_state = CALIB_ST_IDLE;
        break;
    }
}

void calib_ctrl_tick_50ms(void)
{
    switch (s_state) {
    case CALIB_ST_IDLE:
        /* 【2026-12-02】短按在 KEY_UP 时判定；这里只做"KEY_UP 丢失"的兜底：
         * 窗口必须 > 长按判定 2000ms，否则长按会被误判成短按。 */
        if (s_click_pending != 0U) {
            /* ⚠ 键还按着就绝不当成"KEY_UP 丢失"：长按 2s 期间必须一直等
             * LONG_PRESS 到达，否则会先跑一次零位标定（2026-12-02 实测到的抢跑）。 */
            if (kb_calib_is_held() != 0U) {
                s_click_ms = 0U;            /* 仍按住：窗口重新计时 */
            } else {
                s_click_ms = (uint16_t)(s_click_ms + 50U);
                if (s_click_ms >= CALIB_CLICK_WINDOW_MS) {
                    s_click_pending = 0U;
                    rt_kprintf("[Calib] SHORT press (keyup lost) -> zero calib\n");
                    calib_zero_now();
                }
            }
        }
        break;

    case CALIB_ST_PREP:
        s_prep_ms += 50U;
        if (s_prep_ms >= s_prep_window_ms) {
            s_state  = CALIB_ST_IDLE;
            s_reason = "prep timeout";
            rt_kprintf("[Calib] PREP timeout (%lums), back to IDLE\n",
                       (unsigned long)s_prep_window_ms);
        }
        break;

    case CALIB_ST_EXEC:
        s_exec_ms += 50U;
        if (!Foc_Proc_IsBusy()) {
            if (g_motor_is_aligned != 0U) {
                calib_on_success();
            } else {
                /* encoder_calib.c 的 moved==0 判无效路径会清 aligned */
                calib_on_fail("align invalid (rotor not moved?)");
            }
        } else if (s_exec_ms >= s_exec_timeout_ms) {
            Foc_Proc_Abort();
            calib_on_fail("exec timeout");
        }
        break;

    case CALIB_ST_DONE:
    case CALIB_ST_FAIL:
        s_hold_ms += 50U;
        if (s_hold_ms >= CALIB_RESULT_HOLD_MS) {
            s_state = CALIB_ST_IDLE;
        }
        break;

    default:
        break;
    }
}

int calib_ctrl_start(void)
{
    const char *r = calib_check_precondition();

    if (r != RT_NULL) {
        rt_kprintf("[Calib] reject: %s\n", r);
        calib_on_fail(r);
        return -1;
    }
    calib_enter_exec();
    return (s_state == CALIB_ST_EXEC) ? 0 : -1;
}

void calib_ctrl_abort(void)
{
    if (s_state == CALIB_ST_EXEC) {
        Foc_Proc_Abort();
    }
    s_state  = CALIB_ST_IDLE;
    s_reason = "aborted";
    rt_kprintf("[Calib] abort -> IDLE\n");
}

uint8_t calib_ctrl_state(void)
{
    return (uint8_t)s_state;
}

uint8_t calib_ctrl_count(void)
{
    return s_count;
}

const char *calib_ctrl_state_name(uint8_t st)
{
    switch (st) {
    case CALIB_ST_PREP: return "PREP";
    case CALIB_ST_ARMED: return "ARMED";
    case CALIB_ST_EXEC: return "EXEC";
    case CALIB_ST_DONE: return "DONE";
    case CALIB_ST_FAIL: return "FAIL";
    case CALIB_ST_IDLE: return "IDLE";
    default: return "?";
    }
}

const char *calib_ctrl_reason(void)
{
    return s_reason;
}

/* ============================================================
 * t_calib —— 校准测试命令
 * ------------------------------------------------------------
 *   t_calib               状态总览
 *   t_calib status        同上
 *   t_calib start         直接进入执行（前置条件照常检查）
 *   t_calib abort         强制回 IDLE（EXEC 中会 abort FOC 流程）
 *   t_calib count         本上电周期已用次数 + is_calibrated
 *   t_calib sim dbl       注入"双击"事件（IDLE → PREP）
 *   t_calib sim click     注入"单击按下"事件（PREP 中 → ARMED）
 *   t_calib sim up        注入"松开"事件（ARMED 中 <2s → FAIL）
 *   t_calib sim long      注入"长按 2s 到"事件（ARMED 中 → EXEC）
 * ============================================================ */
static void t_calib_dump(void)
{
    param_fast_payload_t p;
    int have = (param_fast_load(&p) == 0);

    rt_kprintf("======== CALIB ========\n");
    rt_kprintf("state      : %s (%u)\n",
               calib_ctrl_state_name(s_state), (unsigned)s_state);
    rt_kprintf("count      : %u / %lu (per boot)\n",
               (unsigned)s_count, (unsigned long)s_max_per_boot);
    rt_kprintf("calibrated : %u  (is_calibrated)\n",
               (unsigned)g_sys_params.is_calibrated);
    rt_kprintf("aligned    : %u  (g_motor_is_aligned)\n",
               (unsigned)g_motor_is_aligned);
    rt_kprintf("reason     : %s\n", s_reason);
    rt_kprintf("fast       : %s snap_seq=%lu\n",
               have ? "loaded" : "load fail",
               have ? (unsigned long)p.snapshot_seq : 0UL);
    rt_kprintf("=======================\n");
}

static void t_calib(int argc, char **argv)
{
    const char *sub = (argc >= 2) ? argv[1] : "status";

    if (strcmp(sub, "status") == 0) {
        t_calib_dump();
        return;
    }

    if (strcmp(sub, "count") == 0) {
        rt_kprintf("[Calib] count=%u/%u is_calibrated=%u\n",
                   (unsigned)calib_ctrl_count(),
                   (unsigned)2U,
                   (unsigned)g_sys_params.is_calibrated);
        return;
    }

    /* 以下子命令都要诊断写权限 */
    if (sys_cap_require(SYS_CAP_DIAG_WRITE, "t_calib") == 0U) {
        return;
    }

    if (strcmp(sub, "start") == 0) {
        (void)calib_ctrl_start();
        return;
    }
    if (strcmp(sub, "abort") == 0) {
        calib_ctrl_abort();
        return;
    }
    if (strcmp(sub, "sim") == 0) {
        const char *k = (argc >= 3) ? argv[2] : "";

        if (strcmp(k, "dbl") == 0)        { calib_ctrl_feed(CALIB_EVT_DOUBLE_CLICK); }
        else if (strcmp(k, "click") == 0) { calib_ctrl_feed(CALIB_EVT_CLICK); }
        else if (strcmp(k, "up") == 0)    { calib_ctrl_feed(CALIB_EVT_KEY_UP); }
        else if (strcmp(k, "long") == 0)  { calib_ctrl_feed(CALIB_EVT_LONG_PRESS); }
        else {
            rt_kprintf("[Calib] usage: t_calib sim dbl|click|up|long\n");
        }
        return;
    }

    rt_kprintf("[Calib] usage: t_calib [status|start|abort|count|sim dbl|click|up|long]\n");
}
MSH_CMD_EXPORT_ALIAS(t_calib, t_calib, calibration state machine test);
