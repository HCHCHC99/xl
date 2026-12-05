/**
 *******************************************************************************
 * @file  protect_cmd.c
 * @brief P4：t_protect 命令集 + 保护参数自动落盘
 *
 *        - stat    : 故障位 / 停机次数 / 关键保护参数
 *        - get     : 查单个保护参数（0x0Dxx / 0x0Exx）
 *        - set     : 改 RAM + FOC OC 参数热更新，等 FOC 回 IDLE 自动落盘
 *        - save    : 立即落盘
 *        - default : 恢复保护参数默认值
 *        - diff    : 列出未落盘的保护参数
 *        - erase   : 擦除整块配置（需 confirm）
 *        - clear   : 清故障位
 *
 *        RTT 只使用 ASCII 与整型；浮点参数按 x100 打印。
 *******************************************************************************
 */

#include "protect_bits.h"
#include "../config/protect_cfg.h"
#include "../config/sys_config.h"
#include "../mode/sys_caps.h"
#include "../motor/foc/core/foc_run.h"
#include "../motor/foc/proc/foc_proc.h"
#include "../motor/foc/foc_protect.h"
#include "../swing/swing_axis.h"
#include "../sequence/seq_control.h"   /* 一键运行中不落盘（步间轴会短暂 IDLE） */
#include "../sequence/seq_engine.h"
#include "../param/param_store.h"      /* param_save_blocked() 原型 */

#include <stdlib.h>
#include <string.h>
#include <rtthread.h>

/* ============================================================
 * 保护参数集合（P3 FOC/环路 + P4 轴/校准）
 * ============================================================ */
static const uint16_t s_prot_ids[] = {
    /* P3 FOC 过流 */
    CFG_ID_PROT_OC_FAST_A_X100, CFG_ID_PROT_OC_FAST_WIN,
    CFG_ID_PROT_OC_SLOW_A_X100, CFG_ID_PROT_OC_SLOW_WIN,
    CFG_ID_PROT_OC_SLOW_CONFIRM_MS,
    CFG_ID_PROT_OC_RECOVER_A_X100, CFG_ID_PROT_OC_RECOVER_MS,
    CFG_ID_PROT_OC_LATCH_TRIPS, CFG_ID_PROT_OC_LATCH_RECOVER_MS,
    CFG_ID_PROT_OC_BLANK_MS,
    /* P3 电流/速度/位置环限幅 */
    CFG_ID_PROT_CL_VMAX_X100, CFG_ID_PROT_CL_IREF_MAX_A_X100,
    CFG_ID_PROT_CL_ITERM_MAX_X100,
    CFG_ID_PROT_SPD_MAX_RPM, CFG_ID_PROT_SPD_ACCEL_RPM_S,
    CFG_ID_PROT_SPD_IQ_LIMIT_MA, CFG_ID_PROT_SPD_ITERM_MAX_MA,
    CFG_ID_PROT_POS_DEC_RPM_S, CFG_ID_PROT_POS_KD_X1000,
    CFG_ID_PROT_POS_VMAX_INIT_RPM, CFG_ID_PROT_POS_IQ_LIMIT_MA,
    CFG_ID_PROT_POS_DB_REV_X1000, CFG_ID_PROT_POS_INPOS_RPM,
    CFG_ID_PROT_POS_ERR_MAX_REV_X1000, CFG_ID_PROT_POS_LIMIT_REV,
    /* P4 轴 */
    CFG_ID_PROT_AXIS_LIMIT_L_X10, CFG_ID_PROT_AXIS_LIMIT_R_X10,
    CFG_ID_PROT_AXIS_STEP_MIN_X10, CFG_ID_PROT_AXIS_STEP_MAX_X10,
    CFG_ID_PROT_AXIS_ZERO_REARM_X10, CFG_ID_PROT_AXIS_ZERO_REARM_MARGIN_X10,
    CFG_ID_PROT_AXIS_LEAD_MAX_X10,
    CFG_ID_PROT_AXIS_JOG_LEAD_STEP_MS, CFG_ID_PROT_AXIS_JOG_LEAD_FULL_MS,
    CFG_ID_PROT_AXIS_TICK_MS, CFG_ID_PROT_AXIS_TARGET_DIV,
    CFG_ID_PROT_AXIS_STOP_TIMEOUT_MS,
    CFG_ID_PROT_AXIS_BRAKE_UNLOCK_MS, CFG_ID_PROT_AXIS_BRAKE_LOCK_MS,
    CFG_ID_PROT_AXIS_BRAKE_TIMEOUT_MS,
    /* P4 校准 */
    CFG_ID_PROT_CAL_PREP_MS, CFG_ID_PROT_CAL_EXEC_TIMEOUT_MS,
    CFG_ID_PROT_CAL_MAX_PER_BOOT,
};

#define PROT_ID_COUNT   ((uint16_t)(sizeof(s_prot_ids) / sizeof(s_prot_ids[0])))

static volatile uint8_t s_dirty = 0U;

/* ============================================================
 * 工具
 * ============================================================ */
static uint8_t is_prot_id(uint16_t id)
{
    uint16_t i;

    for (i = 0U; i < PROT_ID_COUNT; i++) {
        if (s_prot_ids[i] == id) {
            return 1U;
        }
    }
    return 0U;
}

static int32_t parse_id(const char *s)
{
    const cfg_def_t *d;

    if ((s == RT_NULL) || (*s == '\0')) {
        return -1;
    }

    d = sys_config_find_def_by_name(s);
    if (d != RT_NULL) {
        return (int32_t)d->id;
    }

    if ((s[0] == '0') && ((s[1] == 'x') || (s[1] == 'X'))) {
        return (int32_t)strtoul(s, RT_NULL, 16);
    }
    return (int32_t)strtoul(s, RT_NULL, 10);
}

static uint16_t find_item_index(uint16_t id)
{
    uint16_t i;
    uint16_t n = sys_config_item_count();

    for (i = 0U; i < n; i++) {
        const cfg_item_t *it = sys_config_item_at(i);

        if ((it != RT_NULL) && (it->id == id)) {
            return i;
        }
    }
    return 0xFFFFU;
}

static int32_t item_i32(const cfg_item_t *it)
{
    if (it == RT_NULL) {
        return 0;
    }
    switch (it->type) {
        case CFG_T_U8:  return (int32_t)it->v.u8;
        case CFG_T_U16: return (int32_t)it->v.u16;
        case CFG_T_I16: return it->v.i16;
        case CFG_T_I32: return it->v.i32;
        case CFG_T_U32: return (int32_t)it->v.u32;
        default:        return 0;
    }
}

static void print_item(uint16_t id)
{
    const cfg_def_t  *d = sys_config_find_def(id);
    uint16_t          idx;
    const cfg_item_t *it;
    char              valbuf[16];

    if (d == RT_NULL) {
        rt_kprintf("[PRT] id=0x%04X NOT FOUND\n", (unsigned)id);
        return;
    }

    idx = find_item_index(id);
    it  = (idx == 0xFFFFU) ? RT_NULL : sys_config_item_at(idx);

    if ((it != RT_NULL) && (it->type == CFG_T_U32)) {
        rt_snprintf(valbuf, sizeof(valbuf), "%lu", (unsigned long)it->v.u32);
    } else {
        rt_snprintf(valbuf, sizeof(valbuf), "%ld", (long)item_i32(it));
    }

    rt_kprintf("[PRT] 0x%04X %-28s = %-10s def=%-8ld [%ld,%ld] %s%s\r\n",
               (unsigned)d->id, d->name, valbuf, (long)d->def_val,
               (long)d->min_val, (long)d->max_val, d->unit,
               (sys_config_item_is_dirty(idx) != 0U) ? " *" : "");
}

static uint8_t is_foc_oc_id(uint16_t id)
{
    return ((id >= CFG_ID_PROT_OC_FAST_A_X100) &&
            (id <= CFG_ID_PROT_OC_BLANK_MS)) ? 1U : 0U;
}

/* ============================================================
 * stat
 * ============================================================ */
static void cmd_stat(void)
{
    uint32_t bits = Protect_GetBits();
    uint8_t  last = Protect_GetLastFault();
    uint32_t tmp;
    uint8_t  bit;
    int32_t  v;

    rt_kprintf("\r\n========== PROTECT ==========\r\n");
    rt_kprintf("bits       : 0x%08lX\r\n", (unsigned long)bits);
    rt_kprintf("last       : %s", (last < 32U) ? "" : "none\r\n");
    if (last < 32U) {
        rt_kprintf("%u (%s)\r\n", (unsigned)last, Protect_BitName(last));
    }
    rt_kprintf("stops      : %u\r\n", (unsigned)Protect_GetStopCount());
    rt_kprintf("foc_mode   : %u  proc_busy=%u\r\n",
               (unsigned)Foc_Run_GetMode(),
               (unsigned)(Foc_Proc_IsBusy() ? 1U : 0U));

    tmp = bits;
    while (tmp != 0U) {
        bit = (uint8_t)__builtin_ctz(tmp);
        rt_kprintf("  [%2u] %s\r\n", (unsigned)bit, Protect_BitName(bit));
        tmp &= ~(1UL << bit);
    }

    v = 0; (void)sys_config_get_i32(CFG_ID_PROT_OC_FAST_A_X100, &v);
    rt_kprintf("OC fast    : %ld.%02ldA win=", (long)(v / 100), (long)(v % 100));
    v = 0; (void)sys_config_get_i32(CFG_ID_PROT_OC_FAST_WIN, &v);
    rt_kprintf("%ld", (long)v);
    v = 0; (void)sys_config_get_i32(CFG_ID_PROT_OC_SLOW_A_X100, &v);
    rt_kprintf("  slow=%ld.%02ldA win=", (long)(v / 100), (long)(v % 100));
    v = 0; (void)sys_config_get_i32(CFG_ID_PROT_OC_SLOW_WIN, &v);
    rt_kprintf("%ld\r\n", (long)v);
    v = 0; (void)sys_config_get_i32(CFG_ID_PROT_OC_SLOW_CONFIRM_MS, &v);
    rt_kprintf("OC confirm : %ldms  blank=", (long)v);
    v = 0; (void)sys_config_get_i32(CFG_ID_PROT_OC_BLANK_MS, &v);
    rt_kprintf("%ldms  dirty=%u\r\n", (long)v, (unsigned)s_dirty);
    rt_kprintf("=============================\r\n\r\n");
}

/* ============================================================
 * diff
 * ============================================================ */
static void cmd_diff(void)
{
    uint16_t i;
    uint16_t idx;
    uint32_t cnt = 0U;

    rt_kprintf("[PRT] unsaved protection params:\r\n");

    for (i = 0U; i < PROT_ID_COUNT; i++) {
        idx = find_item_index(s_prot_ids[i]);
        if ((idx != 0xFFFFU) && (sys_config_item_is_dirty(idx) != 0U)) {
            print_item(s_prot_ids[i]);
            cnt++;
        }
    }

    if (cnt == 0U) {
        rt_kprintf("  (none, all persisted)\r\n");
    } else {
        rt_kprintf("  run 't_protect save' to persist %lu item(s)\r\n",
                   (unsigned long)cnt);
    }
}

/* ============================================================
 * default
 * ============================================================ */
static void cmd_default(const char *arg)
{
    uint16_t i;
    int32_t  id;
    uint8_t  all = 0U;

    if ((arg == RT_NULL) || (strcmp(arg, "all") == 0)) {
        all = 1U;
    } else {
        id = parse_id(arg);
        if (id < 0) {
            rt_kprintf("[PRT] bad id\r\n");
            return;
        }
        if (is_prot_id((uint16_t)id) == 0U) {
            rt_kprintf("[PRT] id=0x%04X is not a protection param\r\n", (unsigned)id);
            return;
        }
        (void)sys_config_restore_default((uint16_t)id);
        s_dirty = 1U;
        (void)Foc_Protect_ApplyCfg();
        return;
    }

    if (all != 0U) {
        for (i = 0U; i < PROT_ID_COUNT; i++) {
            (void)sys_config_restore_default(s_prot_ids[i]);
        }
        s_dirty = 1U;
        (void)Foc_Protect_ApplyCfg();
    }
}

/* ============================================================
 * t_protect 入口
 * ============================================================ */
static void t_protect(int argc, char **argv)
{
    const char *sub = (argc >= 2) ? argv[1] : "stat";

    if (sys_cap_require(SYS_CAP_DIAG_READ, "t_protect") == 0U) {
        return;
    }

    if (strcmp(sub, "stat") == 0) {
        cmd_stat();
        return;
    }

    if (strcmp(sub, "get") == 0) {
        int32_t id;

        if (argc < 3) {
            rt_kprintf("[PRT] usage: t_protect get <id|name>\r\n");
            return;
        }
        id = parse_id(argv[2]);
        if ((id < 0) || (is_prot_id((uint16_t)id) == 0U)) {
            rt_kprintf("[PRT] id=0x%04X is not a protection param\r\n", (unsigned)id);
            return;
        }
        print_item((uint16_t)id);
        return;
    }

    if (strcmp(sub, "set") == 0) {
        int32_t id;
        int32_t val;

        if (argc < 4) {
            rt_kprintf("[PRT] usage: t_protect set <id|name> <value>\r\n");
            return;
        }
        if (sys_cap_require(SYS_CAP_PARAM_WRITE, "t_protect set") == 0U) {
            return;
        }

        id = parse_id(argv[2]);
        if ((id < 0) || (is_prot_id((uint16_t)id) == 0U)) {
            rt_kprintf("[PRT] id=0x%04X is not a protection param\r\n", (unsigned)id);
            return;
        }

        val = (int32_t)strtol(argv[3], RT_NULL, 0);
        if (sys_config_set_i32((uint16_t)id, val) != 0) {
            return;
        }

        s_dirty = 1U;
        if (is_foc_oc_id((uint16_t)id) != 0U) {
            (void)Foc_Protect_ApplyCfg();
        }
        print_item((uint16_t)id);
        rt_kprintf("[PRT] RAM only; auto-save when FOC IDLE (or 't_protect save')\r\n");
        return;
    }

    if (strcmp(sub, "save") == 0) {
        if (sys_cap_require(SYS_CAP_PARAM_WRITE, "t_protect save") == 0U) {
            return;
        }
        if (sys_config_save() == 0) {
            s_dirty = 0U;
        }
        return;
    }

    if (strcmp(sub, "diff") == 0) {
        cmd_diff();
        return;
    }

    if (strcmp(sub, "default") == 0) {
        if (sys_cap_require(SYS_CAP_PARAM_WRITE, "t_protect default") == 0U) {
            return;
        }
        cmd_default((argc >= 3) ? argv[2] : RT_NULL);
        rt_kprintf("[PRT] defaults in RAM; auto-save when FOC IDLE\r\n");
        return;
    }

    if (strcmp(sub, "erase") == 0) {
        if ((argc < 3) || (strcmp(argv[2], "confirm") != 0)) {
            rt_kprintf("[PRT] erase will reset ALL params to default.\r\n");
            rt_kprintf("      run 't_protect erase confirm' to proceed\r\n");
            return;
        }
        if (sys_cap_require(SYS_CAP_PARAM_WRITE, "t_protect erase") == 0U) {
            return;
        }
        if (sys_config_erase() == 0) {
            s_dirty = 0U;
        }
        (void)Foc_Protect_ApplyCfg();
        return;
    }

    if (strcmp(sub, "clear") == 0) {
        Protect_ClearBits(0xFFFFFFFFUL);
        rt_kprintf("[PRT] fault bits cleared\r\n");
        return;
    }

    rt_kprintf("[PRT] unknown sub-command: %s\r\n", sub);
    rt_kprintf("  stat | get <id> | set <id> <val> | save | diff\r\n");
    rt_kprintf("  default [id|all] | erase confirm | clear\r\n");
}

/* ============================================================
 * 参数保存门禁（2026-12-05）
 * ------------------------------------------------------------
 * 覆盖 param_store.c 的 weak 定义：返回 1 = 现在不能擦写 flash。
 *
 * 为什么放在这里：安全态判据本来就只在本文件出现过
 * （Protect_AutoSavePoll），放一起保证"能不能写 flash"只有一个口径。
 *
 * 判据（与 优化.md §10.1-5 基本一致，轴侧多了 FAULT）：
 *   FOC 必须回 IDLE（focmode 0）；
 *   不能有一次性流程（focmode 3 对齐 / 5 / 6 / 7 / 12 / 13）；
 *   轴必须已停（IDLE，或 abort 后的 FAULT —— 两者都不在动）；
 *   一键序列未结束不算停。
 * 注意：focmode 9（速度环 rpm=0）与 focmode 10（位置保持）都算"在动"。
 * ============================================================ */
uint8_t param_save_blocked(void)
{
    const seq_ctrl_context_t *sctx = seq_control_get_context();
    swing_axis_state_t        ast  = swing_axis_get_state();

    if (Foc_Run_GetMode() != FOC_RUN_IDLE) { return 1U; }
    if (Foc_Proc_IsBusy())                 { return 1U; }
    /* 轴侧只看"是否还在动"：IDLE 与 FAULT 都算已停。
     * FAULT 必须放行 —— swing_axis_abort() 会把轴钉在 SWING_AXIS_FAULT
     * 直到下一次按键，若把它当"忙"，一键中止 / 急停之后挂着的参数
     * 就永远等不到落盘（2026-12-05 补）。abort 内部已做 FOC IDLE + 锁闸。 */
    if ((ast != SWING_AXIS_IDLE) && (ast != SWING_AXIS_FAULT)) {
        return 1U;
    }
    /* 一键运行中：步与步之间轴会短暂回 IDLE，但整个序列没结束，
     * 仍视为"在动"，避免在序列中途擦写 flash。 */
    if ((sctx != RT_NULL) && (seq_engine_is_active(&sctx->engine) != 0U)) {
        return 1U;
    }
    return 0U;
}

/* ============================================================
 * 自动落盘：t_protect 改过 RAM 后，等 FOC 回 IDLE 再保存
 * ============================================================ */
void Protect_AutoSavePoll(void)
{
    if (s_dirty == 0U) {
        return;
    }

    /* 安全态口径复用同一门禁，避免两套判据漂移 */
    if (param_save_blocked() != 0U) {
        return;
    }

    if (sys_config_save() == 0) {
        s_dirty = 0U;
        rt_kprintf("[PRT] cfg save requested (FOC IDLE)\r\n");
    } else {
        rt_kprintf("[PRT] cfg save request failed, will retry\r\n");
    }
}

MSH_CMD_EXPORT_ALIAS(t_protect, t_protect, protection fault bits and params);
