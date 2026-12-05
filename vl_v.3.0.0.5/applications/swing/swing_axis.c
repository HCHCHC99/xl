/**
 * @file    swing_axis.c
 * @brief   回转轴适配层（H1-A）
 *
 * 关键口径（业务.md §15.19）：
 *   - 手动：位置环超前量跟随，每 100ms 刷新 target = 当前角 ± lead
 *     （短按用单步，长按过渡到刹车距离）
 *   - 每次停→动：等抱闸解锁（~250ms）→ 直接进位置环
 *     （2026-12-01 起**不再做 α 一点式对齐**：电角度由开机恢复或
 *       `focmode 3` 保证，ABZ 实时跟踪转子，每次起动强拖 200ms 属于浪费）
 *   - 松开：位置环减速到 in_pos/30rpm → FOC IDLE → 物理抱闸锁止
 *   - 限位/零点由本层统一 guard，不依赖 swing 状态机的 50ms 刷新
 *   - 筒角来自 FOC ABZ 计数 + mech 换算，t_axis zero 写 RAM 零点
 */

#include "swing_axis.h"

#include <math.h>
#include <rtthread.h>
#include <finsh.h>
#include <stdlib.h>
#include <string.h>

#include "swing_angle.h"
#include "swing_control.h"              /* g_swing_dir_polarity */
#include "../mode/sys_mode.h"           /* t_axis 也走模式门禁 */
#include "../bsp/bsp_brake.h"
#include "../hw/hw_brake.h"
#include "../motor/drv/hw_encoder.h"    /* g_enc_elec_dir / hw_encoder_get_count */
#include "../motor/foc/core/foc_run.h"
#include "../motor/foc/encoder_calib.h"   /* g_motor_is_aligned */
#include "../motor/foc/proc/foc_proc.h"
#include "../motor/foc/foc_speed_loop.h"
#include "../motor/foc/foc_position_loop.h"
#include "../angle/mech_cfg.h"
#include "../angle/mech_cfg_store.h"
#include "../config/dir_config.h"       /* 方向宏：CFG_FOC_POS_SIGN 等 */
#include "../config/param_defaults.h"   /* 默认参数值（2026-11-24） */
#include "../config/sys_config.h"       /* 位置环参数覆盖（0x0B09~0x0B0C） */
#include "../mode/sys_caps.h"           /* t_axis 参数写入门禁 */
#include "../config/time_cfg.h"          /* 时间常量集中表 */
#include "../config/protect_cfg.h"        /* PRT_* 保护参数统一入口 */
#include "../protect/protect_bits.h"      /* 统一故障位 */
#include "../service/input_sim.h"         /* g_bench_nolimit：测功模式放行限位/过零 */

#define AXIS_TICK_MS            (s_ax.tick_ms)
#define AXIS_TARGET_DIV         (s_ax.target_div)      /* 50ms * 2 = 100ms */
/* 【2026-11-24】与 swing_angle 的电子限位统一（-101.0°/+216.0°）。
 * 这里只约束"按键/一键"的目标；focmode 10 走 g_pos_limit_rev（±1e6 rev），
 * 不受本限位影响。越限时按键只能往回收（方向准入），见 axis_admit_target()。 */
#define AXIS_LIMIT_LEFT_X10     (s_ax.limit_l_x10)
#define AXIS_LIMIT_RIGHT_X10    (s_ax.limit_r_x10)
#define AXIS_STEP_MIN_X10       (s_ax.step_min_x10)   /* 1.0 deg */
#define AXIS_STEP_MAX_X10       (s_ax.step_max_x10)   /* 10.0 deg */

/* 【B 方案 / 2026-12-01】手动点动的"超前量"调度。
 *
 * 问题：位置环速度指令取刹车包络 vallow = min(vmax, sqrt(120·dec·(|err|−db)))
 *       （见 foc_position_loop.c），
 *       点动时 err 只有一个步长（vmax=2600 → 2.17° ≈ 6.5 电机圈），
 *       vallow 被压到 883 rpm，vmax 根本用不上。
 * 做法：长按时让目标超前"一个刹车距离 × 增益"，err 恒大于刹车距离 → 包络饱和，
 *       直接跑满 vmax；短按仍用原步长，保留微动。
 *
 * 【2026-12-05 追加增益】只超前"一个刹车距离"时，err 恰好落在饱和临界点：
 *   刷新瞬间 vallow ≈ vmax − db 修正（2470），100 ms 内误差被吃掉约 4 电机圈，
 *   vallow 掉到 2200 —— 速度环 accel 只有 1000 rpm/s，追不上这个锯齿，
 *   实测长按稳定在 2200，到不了 2500。
 *   乘 1.5 后 err 全程大于刹车距离，包络始终钳在 vmax（实测可稳定 2500）。
 *   松手时 swing_axis_stop() 按"当前实际速度 + dec"重算停车点，与本增益无关，
 *   所以滑行距离仍是 6.9°。过零截停也因此多了约 2° 的采样余量。
 *
 * 单位换算：1 筒度 = 3 电机圈；1 x10 = 0.1 筒度 = 0.3 电机圈。
 *           所以 筒角x10 = 电机圈 / 0.3 = 电机圈 * 10/3。 */
#define AXIS_LEAD_STEP_MS       (s_ax.jog_lead_step_ms)  /* 前 300 ms 用原步长（微动） */
#define AXIS_LEAD_FULL_MS       (s_ax.jog_lead_full_ms)  /* 800 ms 后跑满刹车距离 */
#define AXIS_LEAD_MAX_X10       (s_ax.lead_max_x10)      /* 超前量上限 50° */
#define AXIS_LEAD_GAIN_X100     ((int32_t)PRT_AXIS_LEAD_GAIN_X100)  /* 超前量 ×1.5，见上方说明 */

/* 过零截停"重新武装"阈值：离开 0° 超过该角度后，下一次接近 0° 才再次截停 */
#define AXIS_ZERO_REARM_X10     (s_ax.zero_rearm_x10)    /* 10.0 deg（下限） */
/* 在"刹车距离"之上再留的余量：阈值必须把钳位点整个包进去，见 axis_refresh_guard() */
#define AXIS_ZERO_REARM_MARGIN_X10  (s_ax.zero_rearm_margin_x10)  /* 5.0 deg */

/* 【H1-B】速度按用途分档：
 *   手动点动 = PRT_AXIS_VMAX_JOG（当前 2500 rpm）
 *   绝对目标 = PRT_AXIS_VMAX_ABS（当前 2500 rpm）
 * 2026-11-24 起可在运行期用 t_axis vmax/accel/dec/iqlim 覆盖，见下方 s_ovr。 */
#define AXIS_JOG_RPM            ((float)PRT_AXIS_VMAX_JOG)
#define AXIS_ABS_RPM            ((float)PRT_AXIS_VMAX_ABS)
#define AXIS_ABS_ACCEL_RPM_S    ((float)PRT_AXIS_ACCEL_ABS)
#define AXIS_ABS_DEC_RPM_S      ((float)PRT_AXIS_DEC_ABS)
#define AXIS_JOG_ACCEL_STEP_RPM_S  ((float)PRT_AXIS_ACCEL_JOG_STEP)
#define AXIS_JOG_ACCEL_CONT_RPM_S  ((float)PRT_AXIS_ACCEL_JOG_CONT)
#define AXIS_JOG_DEC_RPM_S      ((float)PRT_AXIS_DEC_JOG)
#define AXIS_STEP_X10_DEF       ((int32_t)PRT_AXIS_STEP_X10)
#define AXIS_STOP_MARGIN_X10    ((int32_t)PRT_AXIS_STOP_MARGIN_X10)

typedef struct {
    swing_axis_state_t state;
    uint8_t  dir;               /* 1 left / 2 right */
    uint8_t  pending;
    uint8_t  abs_mode;
    uint8_t  zero_valid;
    uint8_t  zero_pending;
    uint8_t  wait_zero;
    uint8_t  forbid_dir;
    uint8_t  zero_armed;        /* 【2026-11-24】本次按压是否允许过零截停 */
    uint8_t  over_refused;      /* 越限向外拒绝已打印（防 100ms 刷屏） */
    uint8_t  stop_req;
    uint8_t  tick_div;
    uint8_t  manual_resume;     /* 【B1】手动接管一键：停稳后不锁闸，转 jog */
    uint8_t  jog_phase;         /* 0=STEP 固定单步，1=CONT 连续 lead */
    uint8_t  zero_stopped;      /* 本次按压已被过零截停，停止时不再改目标 */
    int32_t  zero_raw_x10;
    int32_t  abs_target_x10;
    int32_t  last_target_x10;
    int32_t  limit_l_x10;
    int32_t  limit_r_x10;
    int32_t  step_min_x10;
    int32_t  step_max_x10;
    int32_t  zero_rearm_x10;
    int32_t  zero_rearm_margin_x10;
    int32_t  lead_max_x10;
    uint32_t tick_ms;
    uint32_t target_div;
    uint32_t stop_timeout_ms;
    uint32_t jog_lead_step_ms;
    uint32_t jog_lead_full_ms;
    uint32_t cmd_tick;
    uint32_t stop_tick;
} swing_axis_ctx_t;

static swing_axis_ctx_t s_ax;

/* ============================================================
 * 位置环参数覆盖（2026-11-24 / 方案 A）
 * ------------------------------------------------------------
 * mask 位 = 该参数被 t_axis 覆盖（非 0 值）；
 * 未覆盖时 axis_enter_position() 用 param_defaults.h 的内置默认。
 * 掉电保存：t_axis save 写 sys_config 0x0B09~0x0B0C，重启后生效。
 * ============================================================ */
#define AXIS_OVR_VMAX           (1U << 0)
#define AXIS_OVR_IQLIM          (1U << 1)
#define AXIS_OVR_ACCEL          (1U << 2)
#define AXIS_OVR_DEC            (1U << 3)

static struct {
    uint8_t mask;
    int32_t vmax;
    int32_t iqlim;
    int32_t accel;
    int32_t dec;
} s_ovr;

/* 从慢区读覆盖值（>0 才生效） */
static void axis_ovr_load(void)
{
    int32_t v;

    memset(&s_ovr, 0, sizeof(s_ovr));

    if ((sys_config_get_i32(CFG_ID_AXIS_VMAX_RPM, &v) == 0) && (v > 0)) {
        s_ovr.mask |= AXIS_OVR_VMAX;
        s_ovr.vmax = v;
    }
    if ((sys_config_get_i32(CFG_ID_AXIS_IQ_LIMIT_MA, &v) == 0) && (v > 0)) {
        s_ovr.mask |= AXIS_OVR_IQLIM;
        s_ovr.iqlim = v;
    }
    if ((sys_config_get_i32(CFG_ID_AXIS_ACCEL_RPM_S, &v) == 0) && (v > 0)) {
        s_ovr.mask |= AXIS_OVR_ACCEL;
        s_ovr.accel = v;
    }
    if ((sys_config_get_i32(CFG_ID_AXIS_DEC_RPM_S, &v) == 0) && (v > 0)) {
        s_ovr.mask |= AXIS_OVR_DEC;
        s_ovr.dec = v;
    }

    if (s_ovr.mask != 0U) {
        rt_kprintf("[Axis] loop ovr: mask=0x%X vmax=%ld accel=%ld dec=%ld iqlim=%ld\n",
                   (unsigned)s_ovr.mask,
                   (long)((s_ovr.mask & AXIS_OVR_VMAX)  ? s_ovr.vmax  : 0),
                   (long)((s_ovr.mask & AXIS_OVR_ACCEL) ? s_ovr.accel : 0),
                   (long)((s_ovr.mask & AXIS_OVR_DEC)   ? s_ovr.dec   : 0),
                   (long)((s_ovr.mask & AXIS_OVR_IQLIM) ? s_ovr.iqlim : 0));
    }
}

/* ============================================================
 * 筒角（本层独立于 abs_angle 解算）
 * ============================================================ */
static int32_t axis_raw_x10(void)
{
    const mech_rt_t *rt = mech_get_rt();
    int32_t x10;

    if ((rt == RT_NULL) || (rt->out_den == 0U)) {
        return 0;
    }

    x10 = mech_div_round64((int64_t)hw_encoder_get_count() *
                           (int64_t)rt->out_num,
                           (int64_t)rt->out_den);

    /* 统一到 FOC 机械正方向，再按 UI 配置决定是否反向 */
    x10 *= HW_ENC_DIR_SIGN();
    if (g_swing_dir_polarity != 0U) {
        x10 = -x10;
    }
    return x10;
}

static int32_t axis_tube_x10(void)
{
    if (s_ax.zero_valid == 0U) {
        return axis_raw_x10();
    }
    return axis_raw_x10() - s_ax.zero_raw_x10;
}

void swing_axis_set_tube_x10(int32_t target_x10)
{
    s_ax.zero_raw_x10 = axis_raw_x10() - target_x10;
    s_ax.zero_valid   = 1U;
    s_ax.last_target_x10 = target_x10;
}

/* 位置环方向：angle_x10 已统一到 FOC 机械正方向并已按 UI 反向；
 * 这里只把 UI 反向再翻回去，得到内部 FOC rev。
 * 不能再乘 D：angle 已含 D，重复乘会反向。 */
static float axis_angle_to_rev(int32_t angle_x10)
{
    float sign = (g_swing_dir_polarity != 0U) ? -1.0f : 1.0f;
    return (float)angle_x10 * 0.3f * sign;
}

/* ============================================================
 * 统一的位置环目标写入点
 * ------------------------------------------------------------
 * 单步点动真正决定目标的只有两个函数：
 *     axis_set_initial_target()   -> "init"  / "initA"
 *     axis_update_target()        -> "upd"
 * 其余路径也写同一个变量，用 src 区分来源（便于排障时定位）：
 *     "init"  手动点动进入位置环时的初始目标（= 当前角，保持）
 *     "initA" 一键/绝对目标进入位置环时的初始目标（= abs_target）
 *     "upd"   手动点动每 100 ms 的跟随更新（lead 目标）
 *     "move"  一键 A->B 抢占 / t_axis move 重定向
 *     "abrt"  中止绝对移动 -> 就地保持
 *     "tkov"  手动接管一键 -> 就地减速
 *     "zero"  t_axis zero -> 目标清零
 *
 * src 目前不参与控制、也不打印（2026-12-01 的临时 target/armed 打印已移除）；
 * 需要再排障时，在这里加一行 rt_kprintf 即可覆盖所有写入路径。
 * 注意：FOC 层也会改 g_pos_target_rev（Foc_Position_Reset、
 * g_pos_zero_req、focmode set rev），那些不经本函数。
 * ============================================================ */
static void axis_commit_target(int32_t target_x10, const char *src)
{
    (void)src;

    s_ax.last_target_x10 = target_x10;
    g_pos_target_rev     = axis_angle_to_rev(target_x10);
}

/* 短按单步：固定 PRT_AXIS_STEP_X10（默认 1.0°）。
 * step_min/max 仅作为运行期边界，不再按速度动态放大，
 * 否则 2500 rpm 时短按会变成 2.1° 以上。 */
static int32_t axis_step_x10(void)
{
    int32_t step_x10 = AXIS_STEP_X10_DEF;

    if (step_x10 < AXIS_STEP_MIN_X10) step_x10 = AXIS_STEP_MIN_X10;
    if (step_x10 > AXIS_STEP_MAX_X10) step_x10 = AXIS_STEP_MAX_X10;
    return step_x10;
}

/* 【B 方案 / 2026-12-01】刹车距离（筒角 x10）：
 *   d(电机圈) = v² / (120·dec)
 *   筒角 x10  = d / 0.3
 * 直接使用 g_pos_dec_rpm_s；加速/减速已拆开，不能再钳到 g_spd_accel_rpm_s，
 * 否则 PRT_AXIS_DEC_JOG 设 2500 会被静默压回 500。 */
static int32_t axis_brake_dist_x10(float rpm)
{
    float dec = g_pos_dec_rpm_s;
    float d_rev;
    float x10;

    if (dec < 1.0f) { dec = 1.0f; }
    if (rpm < 0.0f) { rpm = -rpm; }

    d_rev = (rpm * rpm) / (120.0f * dec);
    x10   = d_rev / 0.3f;

    if (x10 < (float)AXIS_STEP_MIN_X10) { x10 = (float)AXIS_STEP_MIN_X10; }
    if (x10 > (float)AXIS_LEAD_MAX_X10) { x10 = (float)AXIS_LEAD_MAX_X10; }

    return (int32_t)(x10 + 0.5f);
}

/* 停止用刹车距离：低速返回 0，不套用"至少一步"的下限。
 * 松开/反向/双按时用它算预测停车点。 */
static int32_t axis_stop_dist_x10(float rpm)
{
    float dec = g_pos_dec_rpm_s;
    float d_rev;
    float x10;

    if (dec < 1.0f) { dec = 1.0f; }
    if (rpm < 0.0f) { rpm = -rpm; }
    if (rpm < 20.0f) { return 0; }

    d_rev = (rpm * rpm) / (120.0f * dec);
    x10   = d_rev / 0.3f;

    if (x10 < 0.0f) { x10 = 0.0f; }
    if (x10 > (float)AXIS_LEAD_MAX_X10) { x10 = (float)AXIS_LEAD_MAX_X10; }

    return (int32_t)(x10 + 0.5f);
}

/* 按住时长 → 超前量：0~300ms 用原步长，300~800ms 线性过渡到"刹车距离 × 增益" */
static int32_t axis_lead_x10(uint32_t hold_ms)
{
    int32_t step = axis_step_x10();
    int32_t lead;
    uint32_t t;
    uint32_t span = (uint32_t)(AXIS_LEAD_FULL_MS - AXIS_LEAD_STEP_MS);

    /* 【2026-12-05】超前量 = 刹车距离 × AXIS_LEAD_GAIN_X100/100。
     * 只用"一个刹车距离"时，err 恰好等于饱和临界值：刷新瞬间 vallow≈vmax−db，
     * 100 ms 内误差被吃掉约 4 电机圈 → vallow 掉到 2200，速度环 accel 1000 rpm/s
     * 追不上这个锯齿，长按实测只有 2200。
     * ×1.5 后 err 全程大于刹车距离，包络持续钳在 vmax（长按可到 2500）。
     * 松手停车距离由 swing_axis_stop() 按"当前实际速度 + dec"重算，与本增益无关。 */
    lead = (axis_brake_dist_x10(g_pos_v_max_rpm) * AXIS_LEAD_GAIN_X100) / 100;
    if (lead > AXIS_LEAD_MAX_X10) {
        lead = AXIS_LEAD_MAX_X10;
    }

    if (lead <= step) {
        return step;
    }
    if (hold_ms <= AXIS_LEAD_STEP_MS) {
        return step;
    }

    t = hold_ms - AXIS_LEAD_STEP_MS;
    if (t >= span) {
        return lead;
    }

    return step + (int32_t)(((int64_t)(lead - step) * (int64_t)t) / (int64_t)span);
}

static const char *brake_name(hw_brake_state_t st)
{
    switch (st) {
    case BRAKE_STATE_LOCKED:    return "LOCKED";
    case BRAKE_STATE_UNLOCKING: return "UNLOCKING";
    case BRAKE_STATE_UNLOCKED:  return "UNLOCKED";
    case BRAKE_STATE_LOCKING:   return "LOCKING";
    case BRAKE_STATE_FAULT:     return "FAULT";
    default:                    return "?";
    }
}

const char *swing_axis_state_name(swing_axis_state_t st)
{
    switch (st) {
    case SWING_AXIS_IDLE:       return "IDLE";
    case SWING_AXIS_WAIT_BRAKE: return "WAIT_BRAKE";
    case SWING_AXIS_ALIGN:      return "ALIGN";
    case SWING_AXIS_GATE:       return "GATE";
    case SWING_AXIS_POSITION:   return "POSITION";
    case SWING_AXIS_STOPPING:   return "STOPPING";
    case SWING_AXIS_LOCK_WAIT:  return "LOCK_WAIT";
    case SWING_AXIS_FAULT:      return "FAULT";
    default:                    return "?";
    }
}

/* ============================================================
 * 限位 / 零点 guard（2026-11-24 改"方向准入"）
 * ============================================================ */

/* 越限方向准入：
 *   cur 在 [L,R] 内 → 目标 clamp 到区间（最多差一个 step）；
 *   cur > R        → 只接受"减小"（向内），向外直接拒绝，**不改写目标**；
 *   cur < L        → 只接受"增大"（向内），向外直接拒绝。
 * 返回 1 = 允许（*target 有效），0 = 拒绝（保持最后目标不动）。
 *
 * 这样 focmode 10 把筒开出限位后，按键仍能"平滑回收"，不会跳变、
 * 也不会因为目标被改写到 2150 而卡死。 */
static uint8_t axis_admit_target(int32_t cur, int32_t dir, int32_t *target)
{
    int32_t t = *target;

    /* 【测功模式】无软限位：目标原样放行（连夹紧都不做） */
    if (g_bench_nolimit != 0U) {
        *target = t;
        return 1U;
    }

    /* 【2026-12-02】没有绝对基准（SPI 未解算/未标定）时，软限位无从判断，
     * 一律放行——此时只允许手动点动（相对动作），绝对动作在 move_to 拦截。 */
    if (s_ax.zero_valid == 0U) {
        *target = t;
        return 1U;
    }

    if (cur > AXIS_LIMIT_RIGHT_X10) {
        if ((dir != SWING_AXIS_DIR_LEFT) || (t >= cur)) {
            if (s_ax.over_refused == 0U) {
                s_ax.over_refused = 1U;
                rt_kprintf("[Axis] over-limit high: outward refused cur=%ld target=%ld\n",
                           (long)cur, (long)t);
            }
            (void)Protect_SetBit(PRT_F_LIMIT_RIGHT);
            return 0U;
        }
        *target = t;                    /* 向内：原样放行 */
        return 1U;
    }

    if (cur < AXIS_LIMIT_LEFT_X10) {
        if ((dir != SWING_AXIS_DIR_RIGHT) || (t <= cur)) {
            if (s_ax.over_refused == 0U) {
                s_ax.over_refused = 1U;
                rt_kprintf("[Axis] over-limit low: outward refused cur=%ld target=%ld\n",
                           (long)cur, (long)t);
            }
            (void)Protect_SetBit(PRT_F_LIMIT_LEFT);
            return 0U;
        }
        *target = t;                    /* 向内：原样放行 */
        return 1U;
    }

    if (t > AXIS_LIMIT_RIGHT_X10) {
        t = AXIS_LIMIT_RIGHT_X10;
        (void)Protect_SetBit(PRT_F_LIMIT_RIGHT);
    }
    if (t < AXIS_LIMIT_LEFT_X10) {
        t = AXIS_LIMIT_LEFT_X10;
        (void)Protect_SetBit(PRT_F_LIMIT_LEFT);
    }
    *target = t;
    return 1U;
}

/* 过零截停：每次按压只截一次（zero_armed）。
 *   返回 1 = 正常；0 = 已截停（*target 被改为 0）。 */
static uint8_t axis_zero_stop_guard(int32_t cur, int32_t *target)
{
    /* 【测功模式】不做过零截停（测功要求连续转，不能被 0° 拦住） */
    if (g_bench_nolimit != 0U) {
        return 1U;
    }

    if ((g_swing_angle.need_zero_stop == 0U) || (s_ax.abs_mode != 0U)) {
        return 1U;
    }
    /* 没有业务零点时轴角是 raw，0° 无意义：不能做过零截停。
     * 这一条以前被 start 的 zero_valid 门禁掩盖；现在手动 jog 允许无基准，
     * 必须显式放行，否则会在任意 raw 0 处误停。 */
    if (s_ax.zero_valid == 0U) {
        return 1U;
    }
    if (s_ax.zero_armed == 0U) {
        return 1U;      /* 本次按压已经截过 / 尚未重新武装 → 允许过零 */
    }
    if (((cur > 0) && (*target < 0)) || ((cur < 0) && (*target > 0))) {
        rt_kprintf("[Axis] zero-stop: cur=%ld x10 target=%ld x10 -> clamp 0 (release required)\n",
                   (long)cur, (long)*target);
        (void)Protect_SetBit(PRT_F_ZERO_STOP);
        *target = 0;
        s_ax.zero_armed   = 0U;
        s_ax.zero_stopped = 1U;
        s_ax.stop_req     = 1U;
        return 0U;
    }
    return 1U;
}

/* 每拍重算"越限禁向"与过零重新武装。
 * 越上限只禁右、越下限只禁左；回到区间内清除。 */
static void axis_refresh_guard(void)
{
    int32_t cur;

    /* 【测功模式】无软限位、无过零截停：清掉禁向直接返回。
     * 注意 zero_armed 也保持原样——反正 guard 已被放行，用不上。 */
    if (g_bench_nolimit != 0U) {
        s_ax.forbid_dir   = 0U;
        s_ax.over_refused = 0U;
        return;
    }

    /* 【2026-12-02】无绝对基准：软限位失效，不禁向（只打一次告警） */
    if (s_ax.zero_valid == 0U) {
        static uint8_t s_warned = 0U;

        s_ax.forbid_dir   = 0U;
        s_ax.over_refused = 0U;
        if (s_warned == 0U) {
            s_warned = 1U;
            rt_kprintf("[Axis] WARN: no absolute ref -> soft limits DISABLED (manual jog only)\n");
        }
        return;
    }

    cur = axis_tube_x10();

    if (cur >= AXIS_LIMIT_RIGHT_X10) {
        s_ax.forbid_dir = SWING_AXIS_DIR_RIGHT;
    } else if (cur <= AXIS_LIMIT_LEFT_X10) {
        s_ax.forbid_dir = SWING_AXIS_DIR_LEFT;
    } else {
        s_ax.forbid_dir = 0U;
        s_ax.over_refused = 0U;     /* 回到区间内：允许下一次再打印一次拒绝 */
    }

    /* 【2026-12-01 修】重新武装阈值必须**大于钳位点**。
     *
     * 钳位条件是 cur < lead（lead = 刹车距离，vmax=2600/dec=1000 时 ≈18.8°），
     * 而原来的固定 10° 阈值比钳位点还小 ⇒ 截停后下一拍（50 ms）立刻又武装，
     * 于是"每次按压只截一次"从未生效：停在 0 附近再按一下，第一个目标更新
     * 就得出 target<0，又被立即截停，表现为"再按一次只会抱闸、走不动"。
     * 实测证据：26.4918 clamp@17.9° → armed=0 → 26.5417 又 armed=1（cur=17.2）。
     *
     * 现改为 lead + 5°（保留 10° 作下限）。截停后轴停在 0，|cur| 远小于阈值
     * → armed 保持 0 → 松手重按可正常过零（符合 TC-MAN-004「松开后再按才继续」）；
     * 只有开出 lead+5° 以外再回来才重新武装。 */
    {
        int32_t rearm = axis_brake_dist_x10(g_pos_v_max_rpm) +
                        AXIS_ZERO_REARM_MARGIN_X10;

        if (rearm < AXIS_ZERO_REARM_X10) {
            rearm = AXIS_ZERO_REARM_X10;
        }
        if ((cur > rearm) || (cur < -rearm)) {
            s_ax.zero_armed = 1U;
        }
    }
}

/* ============================================================
 * 初始化 / 状态
 * ============================================================ */
/* P4：轴安全参数（SYSTEM 慢区 0x0E01~0x0E0C）。
 * 先落 PRT 默认，再逐项用慢区覆盖；全部为 REQ_RESTART，只在 init 读一次。 */
static void axis_prot_load(void)
{
    int32_t v;

    s_ax.limit_l_x10           = PRT_AXIS_LIMIT_L_X10;
    s_ax.limit_r_x10           = PRT_AXIS_LIMIT_R_X10;
    s_ax.step_min_x10          = PRT_AXIS_STEP_MIN_X10;
    s_ax.step_max_x10          = PRT_AXIS_STEP_MAX_X10;
    s_ax.zero_rearm_x10        = PRT_AXIS_ZERO_REARM_X10;
    s_ax.zero_rearm_margin_x10 = PRT_AXIS_ZERO_REARM_MARGIN_X10;
    s_ax.lead_max_x10          = PRT_AXIS_LEAD_MAX_X10;
    s_ax.jog_lead_step_ms      = PRT_AXIS_JOG_LEAD_STEP_MS;
    s_ax.jog_lead_full_ms      = PRT_AXIS_JOG_LEAD_FULL_MS;
    s_ax.tick_ms               = PRT_AXIS_TICK_MS;
    s_ax.target_div            = PRT_AXIS_TARGET_DIV;
    s_ax.stop_timeout_ms       = PRT_AXIS_STOP_TIMEOUT_MS;

    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_LIMIT_L_X10, &v) == 0) { s_ax.limit_l_x10 = v; }
    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_LIMIT_R_X10, &v) == 0) { s_ax.limit_r_x10 = v; }
    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_STEP_MIN_X10, &v) == 0) { s_ax.step_min_x10 = v; }
    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_STEP_MAX_X10, &v) == 0) { s_ax.step_max_x10 = v; }
    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_ZERO_REARM_X10, &v) == 0) { s_ax.zero_rearm_x10 = v; }
    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_ZERO_REARM_MARGIN_X10, &v) == 0) { s_ax.zero_rearm_margin_x10 = v; }
    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_LEAD_MAX_X10, &v) == 0) { s_ax.lead_max_x10 = v; }
    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_JOG_LEAD_STEP_MS, &v) == 0) { s_ax.jog_lead_step_ms = (uint32_t)v; }
    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_JOG_LEAD_FULL_MS, &v) == 0) { s_ax.jog_lead_full_ms = (uint32_t)v; }
    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_TICK_MS, &v) == 0) { s_ax.tick_ms = (uint32_t)v; }
    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_TARGET_DIV, &v) == 0) { s_ax.target_div = (uint32_t)v; }
    v = 0; if (sys_config_get_i32(CFG_ID_PROT_AXIS_STOP_TIMEOUT_MS, &v) == 0) { s_ax.stop_timeout_ms = (uint32_t)v; }

    /* 合法性收口：慢区数据可能来自旧固件，不能让 0/反序把状态机卡死 */
    if (s_ax.limit_l_x10 > s_ax.limit_r_x10) {
        int32_t t = s_ax.limit_l_x10;
        s_ax.limit_l_x10 = s_ax.limit_r_x10;
        s_ax.limit_r_x10 = t;
    }
    if (s_ax.step_min_x10 < 1) { s_ax.step_min_x10 = 1; }
    if (s_ax.step_max_x10 < s_ax.step_min_x10) {
        s_ax.step_max_x10 = s_ax.step_min_x10;
    }
    if (s_ax.lead_max_x10 < s_ax.step_max_x10) {
        s_ax.lead_max_x10 = s_ax.step_max_x10;
    }
    if (s_ax.jog_lead_full_ms <= s_ax.jog_lead_step_ms) {
        s_ax.jog_lead_full_ms = s_ax.jog_lead_step_ms + 1U;
    }
    if (s_ax.tick_ms == 0U)              { s_ax.tick_ms = PRT_AXIS_TICK_MS; }
    if (s_ax.target_div == 0U)           { s_ax.target_div = PRT_AXIS_TARGET_DIV; }
    if (s_ax.stop_timeout_ms == 0U)      { s_ax.stop_timeout_ms = PRT_AXIS_STOP_TIMEOUT_MS; }

    rt_kprintf("[Axis] cfg: limit=%ld/%ld x10 step=%ld/%ld tick=%lums div=%lu stop_to=%lums\r\n",
               (long)s_ax.limit_l_x10, (long)s_ax.limit_r_x10,
               (long)s_ax.step_min_x10, (long)s_ax.step_max_x10,
               (unsigned long)s_ax.tick_ms, (unsigned long)s_ax.target_div,
               (unsigned long)s_ax.stop_timeout_ms);
}

void swing_axis_init(void)
{
    memset(&s_ax, 0, sizeof(s_ax));
    s_ax.state      = SWING_AXIS_IDLE;
    s_ax.zero_armed = 1U;       /* 上电默认允许过零截停一次 */

    axis_prot_load();           /* P4：轴安全参数（SYSTEM 慢区） */
    axis_ovr_load();            /* 位置环参数覆盖（慢区 0x0B09~0x0B0C） */

    /* H1-A 默认参数；客户可运行中改这些变量 */
    g_pos_v_max_rpm     = 2500.0f;      /* focmode 10 默认速度（原 1500） */
    g_spd_accel_rpm_s   = 1000.0f;
    g_spd_decel_rpm_s   = 1000.0f;
    g_pos_dec_rpm_s     = 1000.0f;

    rt_kprintf("[Axis] init: H1-A manual position-loop jog (no per-start align)\n");
}

swing_axis_state_t swing_axis_get_state(void)
{
    return s_ax.state;
}

uint8_t swing_axis_is_idle(void)
{
    return (s_ax.state == SWING_AXIS_IDLE) ? 1U : 0U;
}

/* 【H1-B / 2026-11-30】"绝对动作许可" = 已置零 且 无编码器故障。
 *
 * 语义边界（2026-11-30 明确）：
 *   本函数回答的是"能不能按**绝对角**去动 / 去判"，不是"角度值有没有意义"。
 *   使用点：
 *     - seq_actions.c：序列发起 swing_move_to（绝对目标）前的门禁；
 *     - 状态帧 / 灯：是否把回转角当可信值上报。
 *
 *   ⚠ 不要用它去门禁 swing_angle 的角度更新。筒角的增量来自 ABZ，与游标
 *     解算/编码器故障无关；用 encoder_fault 去卡角度更新会造成
 *     "游标解不出 → 角度冻死 → tube_abs/ch19 不动"的连锁。
 *     角度更新已在 swing_angle_update() 里改成无条件执行（2026-11-30）。 */
uint8_t swing_axis_reference_valid(void)
{
    return ((s_ax.zero_valid != 0U) &&
            (g_swing_obj.ctx.encoder_fault == 0U)) ? 1U : 0U;
}

int32_t swing_axis_get_angle_x10(void)
{
    return axis_tube_x10();
}

/* 【2026-12-05】t_axis vmax 的运行期覆盖值（0 = 未覆盖）。
 * 给 t_cfg 做交叉校验用：把 prot_spd_max_rpm 改小时，
 * 若已有更高的 vmax 覆盖，提示"改完也跑不到"。 */
int32_t swing_axis_vmax_override(void)
{
    return ((s_ovr.mask & AXIS_OVR_VMAX) != 0U) ? s_ovr.vmax : 0;
}

uint8_t swing_axis_is_busy(void)
{
    return (s_ax.state != SWING_AXIS_IDLE) ? 1U : 0U;
}

uint8_t swing_axis_get_dir(void)
{
    return s_ax.dir;
}

/* ============================================================
 * 绝对目标上下文
 * ============================================================ */
/* 【2026-12-05】丢弃"绝对目标"上下文。
 * ------------------------------------------------------------
 * 一键（swing_axis_move_to）会把 abs_mode 置 1、abs_target_x10 指向某个
 * 绝对角。一旦一键被打断（超时/故障/手动接管），这套目标必须立刻失效，
 * 否则下一次 axis_enter_position() 会拿它当目标：
 *   - prepare 被 forbid_dir / encoder_fault 提前 return 时不会走到清零点；
 *   - abort_move 原来只在 POSITION 状态清，WAIT_BRAKE/STOPPING 会漏；
 *   - 结果就是"按左按右都朝一键的旧目标跑"，与按键方向无关。
 *
 * 只清"目标来源"，不动 stop_req / state / dir：
 * 停车流程仍要走完，方向仍由 prepare 决定。
 */
static void axis_drop_abs_context(const char *why)
{
    /* 只有"绝对目标"模式才需要收口。
     * 正常手动 jog（abs_mode 已是 0）直接返回，不要动 jog_phase/tick_div，
     * 否则换向/重按时会被迫从 STEP 重新爬一次。 */
    if (s_ax.abs_mode == 0U) {
        return;
    }

    s_ax.abs_mode       = 0U;
    s_ax.abs_target_x10 = 0;
    s_ax.jog_phase      = 0U;
    s_ax.tick_div       = 0U;

    rt_kprintf("[Axis] abs target dropped (%s)\n", why);
}

/* ============================================================
 * 手动按键
 * ============================================================ */
void swing_axis_prepare(uint8_t dir)
{
    if ((dir != SWING_AXIS_DIR_LEFT) && (dir != SWING_AXIS_DIR_RIGHT)) {
        return;
    }

    /* 【2026-12-05】按下方向键 = 明确要手动动作，一键的绝对目标立即作废。
     * 放在所有提前 return 之前：即使本次被编码器故障/未对齐/禁向拒绝，
     * abs_mode 也不会留到下一次动作。 */
    axis_drop_abs_context("manual key");

    /* 【2026-11-24 需求变更】编码器故障时禁止一切回转动（含手动）。
     * 旧口径 Q30-a"故障下仍允许手动转回"已作废，见 swing_trans_table.c。 */
    if (g_swing_obj.ctx.encoder_fault != 0U) {
        rt_kprintf("[Axis] prepare refused: encoder fault\n");
        return;
    }

    /* 【2026-12-02】电角度未校准：不允许起步。
     * 这一层覆盖 t_axis jog（msh 直调 prepare，不经 swing 状态机），
     * 与 swing_actions / axis_enter_position 的两道门禁保持一致。 */
    if (g_motor_is_aligned == 0U) {
        rt_kprintf("[Axis] prepare refused: electrical angle not calibrated (run 'focmode 3')\n");
        return;
    }
    if (s_ax.state == SWING_AXIS_FAULT) {
        /* 故障已清除时允许重新起步（轴状态机自身不感知 ctx 标志） */
        s_ax.state = SWING_AXIS_IDLE;
    }

    /* 先按当前角刷新"越限禁向"：越上限禁右、越下限禁左 */
    axis_refresh_guard();
    s_ax.over_refused = 0U;     /* 新的一次按压，允许重新打印拒绝 */
    s_ax.zero_stopped = 0U;     /* 新按压重新武装过零截停 */

    /* 【B1 / 2026-11-24】手动接管一键。
     * ------------------------------------------------------------
     * 要求：一键执行中按下手动键，必须**立刻接管**并真的按手动方向动，
     * 而不是"只打断、让操作员松手重按"。
     *
     * 做法：轴正被一键占用（POSITION/STOPPING）或刚起步（WAIT_BRAKE/ALIGN/GATE）时，
     *   ① 丢弃一键的绝对目标（abs_mode=0，不再追）；
     *   ② 请求减速停（接管后重新起步不会再做强拖对齐，但必须先停稳）；
     *   ③ 标记 manual_resume，停稳后**不锁闸**，直接重新对齐 → jog；
     *   ④ 起动计时从"接管时刻"重算。
     * 松手时 swing_axis_stop() 会清掉 manual_resume，回到正常锁闸路径。 */
    if ((s_ax.state == SWING_AXIS_POSITION) ||
        (s_ax.state == SWING_AXIS_STOPPING) ||
        (s_ax.state == SWING_AXIS_WAIT_BRAKE) ||
        (s_ax.state == SWING_AXIS_ALIGN) ||
        (s_ax.state == SWING_AXIS_GATE)) {
        s_ax.dir           = dir;
        s_ax.pending       = 1U;
        s_ax.abs_mode      = 0U;       /* 丢掉一键目标 */
        s_ax.manual_resume = 1U;
        s_ax.stop_req      = 0U;       /* 由状态机自己收口，不走 stop 路径 */
        s_ax.tick_div      = 0U;
        s_ax.cmd_tick      = rt_tick_get();
        /* 关键：把位置环目标改成"当前角"，让它就地减速，
         * 否则 STOPPING 期间位置环还在追一键的绝对目标。 */
        axis_commit_target(axis_tube_x10(), "tkov");
        if (s_ax.state == SWING_AXIS_POSITION) {
            s_ax.state     = SWING_AXIS_STOPPING;
            s_ax.stop_tick = rt_tick_get();
        }
        if (hw_brake_get_state(&g_swing_brake) != BRAKE_STATE_UNLOCKED) {
            (void)hw_brake_unlock(&g_swing_brake);
        }
        rt_kprintf("[Axis] manual takeover dir=%s (from %s)\n",
                   (dir == SWING_AXIS_DIR_LEFT) ? "LEFT" : "RIGHT",
                   swing_axis_state_name(s_ax.state));
        return;
    }

    if ((s_ax.state != SWING_AXIS_IDLE) &&
        (s_ax.state != SWING_AXIS_LOCK_WAIT)) {
        return;
    }
    if (s_ax.forbid_dir == dir) {
        rt_kprintf("[Axis] prepare refused: limit forbid dir=%u\n", (unsigned)dir);
        return;
    }

    /* forbid_dir 已由 axis_refresh_guard() 按当前角算好，这里不再清 0 */
    s_ax.dir        = dir;
    s_ax.pending    = 1U;
    s_ax.abs_mode   = 0U;
    s_ax.stop_req   = 0U;
    s_ax.tick_div   = 0U;
    s_ax.cmd_tick   = rt_tick_get();
    s_ax.state      = SWING_AXIS_WAIT_BRAKE;

    rt_kprintf("[Axis] prepare dir=%s t=%lu\n",
               (dir == SWING_AXIS_DIR_LEFT) ? "LEFT" : "RIGHT",
               (unsigned long)s_ax.cmd_tick);
}

uint8_t swing_axis_start(void)
{
    /* 【2026-11-24】编码器故障一票否决：手动 jog 与 t_axis 一视同仁 */
    if (g_swing_obj.ctx.encoder_fault != 0U) {
        rt_kprintf("[Axis] start refused: encoder fault\n");
        return 0U;
    }
    if ((s_ax.dir != SWING_AXIS_DIR_LEFT) &&
        (s_ax.dir != SWING_AXIS_DIR_RIGHT)) {
        rt_kprintf("[Axis] start refused: no direction\n");
        return 0U;
    }
    /* 【2026-12-02 口径】手动点动是相对动作，不要求绝对基准：
     * zero_valid==0 时软限位失效（axis_admit_target/axis_refresh_guard 放行），
     * 只允许手动 jog；绝对动作仍由 swing_axis_move_to() 拦。
     * 这里不能再拦 zero_valid，否则 PROD 冷启动后手动单步/长按全部被拒。 */
    if (!sys_mode_allows_swing_motion()) {
        rt_kprintf("[Axis] start refused: mode not allow swing motion\n");
        return 0U;
    }

    /* 【B1】手动接管进行中：接受起步（真正动作在 tick 里完成） */
    if (s_ax.manual_resume != 0U) {
        return 1U;
    }

    /* 【2026-12-05】兜底：手动 start 不应带着绝对目标。
     * 一键/绝对移动不经过本函数；此处若 abs_mode 仍为 1，只能是一键被打断
     * 后的残留，直接作废，避免 axis_enter_position() 去追旧目标。 */
    if (s_ax.abs_mode != 0U) {
        axis_drop_abs_context("start guard");
    }

    /* 【2026-11-24 台架 D-12】自家启动序列已在跑时，不要用 Foc_Proc busy 挡自己。
     *
     * 现场现象（m 首轮）：按键 → 刹车解锁 → [Axis] align start（OnePoint 启动）
     * → 同一拍状态机进 LEFT_RUNNING 调本函数 → Foc_Proc_IsBusy() 为真
     * → "start refused: FOC proc busy" → 回 LOCKING/IDLE，筒一动不动。
     *
     * 根因：busy 是我们**自己**刚启动的 OnePoint 对齐，不是外部占用。
     * 处理：prepare 已置 pending 且状态在 WAIT_BRAKE/ALIGN/GATE 时直接"已接受"，
     * 抱闸解锁与进入 POSITION 由 tick 推进。 */
    if ((s_ax.pending != 0U) &&
        ((s_ax.state == SWING_AXIS_WAIT_BRAKE) ||
         (s_ax.state == SWING_AXIS_ALIGN) ||
         (s_ax.state == SWING_AXIS_GATE))) {
        /* t_axis jog 是 prepare→start 直调，解锁请求必须在这里补上；
         * 状态机路径此时刹车已 UNLOCKED，不会重复请求。 */
        if (hw_brake_get_state(&g_swing_brake) != BRAKE_STATE_UNLOCKED) {
            (void)hw_brake_unlock(&g_swing_brake);
        }
        return 1U;
    }

    /* 【H1-B】轴正在停止/等锁闸/故障时，不再接受新的起步请求。
     * 典型场景：一键被手动键打断后，轴还在减速；此时又按方向键。
     * 明确拒绝（状态机据此回 LOCKING→IDLE），操作员松手重按即可，
     * 避免"轴还在 STOPPING 却被当成已起步"的半状态。 */
    if ((s_ax.state == SWING_AXIS_STOPPING) ||
        (s_ax.state == SWING_AXIS_LOCK_WAIT) ||
        (s_ax.state == SWING_AXIS_FAULT)) {
        rt_kprintf("[Axis] start refused: axis busy (%s)\n",
                   swing_axis_state_name(s_ax.state));
        return 0U;
    }

    if (Foc_Proc_IsBusy()) {
        rt_kprintf("[Axis] start refused: FOC proc busy\n");
        return 0U;
    }
    /* 按当前角刷新越限禁向后再判（越上限只禁右、越下限只禁左） */
    axis_refresh_guard();
    if (s_ax.forbid_dir == s_ax.dir) {
        rt_kprintf("[Axis] start refused: limit forbid dir=%u\n", (unsigned)s_ax.dir);
        return 0U;
    }
    if (s_ax.pending == 0U) {
        s_ax.pending  = 1U;
        s_ax.cmd_tick = rt_tick_get();
    }
    if (s_ax.state == SWING_AXIS_IDLE) {
        s_ax.state = SWING_AXIS_WAIT_BRAKE;
    }

    if (hw_brake_get_state(&g_swing_brake) != BRAKE_STATE_UNLOCKED) {
        (void)hw_brake_unlock(&g_swing_brake);
    }
    return 1U;
}

/* ============================================================
 * 位置环
 * ============================================================ */
static void axis_set_initial_target(void)
{
    int32_t target_x10;

    if (s_ax.abs_mode != 0U) {
        target_x10 = s_ax.abs_target_x10;
    } else {
        /* 【2026-12-04】手动 jog 的初始目标必须是"当前角 ± 一步"，不能是当前角。
         * 否则第一次 axis_update_target()（默认 100ms 后）之前松手，
         * 目标仍等于当前角 → 实际走 0 步；停车窗口的短按重放是在轴刚进
         * POSITION 的同一拍补 UP，更是必现 0 步。 */
        int32_t cur  = axis_tube_x10();
        int32_t step = axis_step_x10();

        if (s_ax.dir == SWING_AXIS_DIR_LEFT) {
            target_x10 = cur - step;
        } else if (s_ax.dir == SWING_AXIS_DIR_RIGHT) {
            target_x10 = cur + step;
        } else {
            target_x10 = cur;
        }

        /* 与 axis_update_target() 相同的限位/过零约束 */
        if (axis_admit_target(cur, s_ax.dir, &target_x10) == 0U) {
            target_x10 = cur;
        } else {
            (void)axis_zero_stop_guard(cur, &target_x10);
        }
    }

    axis_commit_target(target_x10,
                       (s_ax.abs_mode != 0U) ? "initA" : "init");
}

static void axis_enter_position(void)
{
    /* 【2026-12-02】不再要求人工置零：绝对基准由 SPI 解算自动对齐。
     * 无基准时只能做手动点动（相对），绝对动作由 swing_axis_move_to 拦。 */

    /* 【2026-12-01】起动不再做一点式对齐，所以电角度必须已经可信：
     * 来自开机 ABS_CAL 恢复、或台架档每次上电的 `focmode 3`。
     * 未对齐时位置环会在错的电角度上发力（出力弱/抖动/可能飞车），直接拒绝。 */
    if (g_motor_is_aligned == 0U) {
        rt_kprintf("[Axis] position refused: electrical angle not aligned, run 'focmode 3'\n");
        swing_axis_abort();
        return;
    }

    Foc_Run_SetMode(FOC_RUN_POSITION);
    if (Foc_Run_GetMode() != FOC_RUN_POSITION) {
        rt_kprintf("[Axis] position refused: FOC mode=%d\n",
                   (int)Foc_Run_GetMode());
        swing_axis_abort();
        return;
    }

    /* 【H1-B】按用途选速度档（当前默认 2500 rpm）：
     *   绝对目标（一键）→ PRT_AXIS_VMAX_ABS
     *   手动点动        → PRT_AXIS_VMAX_JOG
     *   手动 STEP 用 500 rpm/s 柔和起步，CONT 用 1000 rpm/s 尽快到额定。 */
    if (s_ax.abs_mode != 0U) {
        g_pos_v_max_rpm   = AXIS_ABS_RPM;
        g_spd_accel_rpm_s = AXIS_ABS_ACCEL_RPM_S;
        g_pos_dec_rpm_s   = AXIS_ABS_DEC_RPM_S;
    } else {
        g_pos_v_max_rpm   = AXIS_JOG_RPM;
        g_spd_accel_rpm_s = AXIS_JOG_ACCEL_STEP_RPM_S;  /* STEP 阶段先用柔和加速 */
        g_pos_dec_rpm_s   = AXIS_JOG_DEC_RPM_S;
    }
    s_ax.jog_phase = 0U;

    /* 【2026-11-24 / 方案 A】覆盖值优先：只替换被 t_axis 设置过的项 */
    if ((s_ovr.mask & AXIS_OVR_VMAX) != 0U) {
        g_pos_v_max_rpm = (float)s_ovr.vmax;
    }
    if ((s_ovr.mask & AXIS_OVR_ACCEL) != 0U) {
        g_spd_accel_rpm_s = (float)s_ovr.accel;
    }
    if ((s_ovr.mask & AXIS_OVR_DEC) != 0U) {
        g_pos_dec_rpm_s = (float)s_ovr.dec;
    }
    if ((s_ovr.mask & AXIS_OVR_IQLIM) != 0U) {
        g_pos_iq_limit_ma = (float)s_ovr.iqlim;
    }

    /* 速度环减速斜率必须与位置环规划减速同源，否则实际减速被旧值卡住 */
    g_spd_decel_rpm_s = g_pos_dec_rpm_s;

    /* t_axis zero 的位置环零点请求，必须在 position 模式里消费一次；
     * 否则紧跟着写的绝对目标会被 zero_req 的 target=0 覆盖。 */
    if (s_ax.zero_pending != 0U) {
        g_pos_zero_req   = 1U;
        s_ax.zero_pending = 0U;
        s_ax.wait_zero    = 1U;
    } else {
        s_ax.wait_zero = 0U;
        axis_set_initial_target();
    }

    s_ax.state    = SWING_AXIS_POSITION;
    s_ax.tick_div = 0U;

    rt_kprintf("[Axis] POSITION: angle_x10=%ld target_x10=%ld rev_x100=%ld zero_wait=%u abs=%u vmax=%ld\n",
               (long)axis_tube_x10(), (long)s_ax.last_target_x10,
               (long)(g_pos_target_rev * 100.0f * CFG_FOC_POS_SIGN), (unsigned)s_ax.wait_zero,
               (unsigned)s_ax.abs_mode, (long)g_pos_v_max_rpm);
}

static void axis_update_target(void)
{
    int32_t cur;
    int32_t target;
    int32_t lead;
    uint32_t hold_ms;

    if (s_ax.abs_mode != 0U) {
        return;     /* 绝对目标已设置，守到 stop */
    }

    hold_ms = (uint32_t)((rt_tick_get() - s_ax.cmd_tick) *
                         1000U / RT_TICK_PER_SECOND);

    /* 两阶段 jog：
     *   STEP 阶段目标已由 axis_set_initial_target() 固定为 1°，
     *   这里直接返回，绝不能再按"当前角 ± lead"去追，否则短按会越走越多。 */
    if (s_ax.jog_phase == 0U) {
        if (hold_ms < AXIS_LEAD_STEP_MS) {
            return;
        }
        s_ax.jog_phase = 1U;
        /* 进入 CONT：允许用更快的加速跑到额定速度；
         * 如果用户用 t_axis accel 显式覆盖，则尊重覆盖值。 */
        if ((s_ovr.mask & AXIS_OVR_ACCEL) != 0U) {
            g_spd_accel_rpm_s = (float)s_ovr.accel;
        } else {
            g_spd_accel_rpm_s = AXIS_JOG_ACCEL_CONT_RPM_S;
        }
        rt_kprintf("[Axis] jog -> CONT (hold=%lums, accel=%ld)\n",
                   (unsigned long)hold_ms, (long)g_spd_accel_rpm_s);
    }

    /* 【B 方案 / 2026-12-01】超前量按按压时长调度：
     * 短按 = 一步（微动）；长按 = 一个刹车距离（err 恒定 → 跑满 vmax）。
     * 注意目标每次都从"当前角"重算，所以 err 恒等于 lead，不会累积跑飞。 */
    lead = axis_lead_x10(hold_ms);

    cur = axis_tube_x10();
    if (s_ax.dir == SWING_AXIS_DIR_LEFT) {
        target = cur - lead;
    } else {
        target = cur + lead;
    }

    /* 越限：只允许向内；向外保持最后目标不动 */
    if (axis_admit_target(cur, s_ax.dir, &target) == 0U) {
        return;
    }

    /* 过零截停（每次按压只截一次；越限回收途中同样生效） */
    (void)axis_zero_stop_guard(cur, &target);

    axis_commit_target(target, "upd");
}

/* ============================================================
 * 停止 / 故障
 * ============================================================ */
/* 【2026-12-05】停止目标策略：
 *  - 绝对移动：保持原目标，不能半路改写（180°→0° 会在 11.3° 停住）；
 *  - 手动 STEP：保持固定的 1° 目标；
 *  - 手动 CONT：按当前实际速度和 g_pos_dec_rpm_s 算预测停车点，
 *    目标 = 当前角 + 刹车距离 + 余量，只改写手动 jog；
 *  - 过零截停：zero_stopped 置位后不再改写，避免覆盖 0° 目标。
 * 这样不会继续跑到旧的 lead（例如长按左时目标 106°），而是按物理可停距离收口。 */

/* 【2026-12-02】用绝对筒角对齐 ABZ 链零点（上电/故障恢复/标定后调用） */
void swing_axis_sync_zero_from_abs(int32_t tube_abs_x10)
{
    int32_t raw = axis_raw_x10();

    s_ax.zero_raw_x10 = raw - tube_abs_x10;
    s_ax.zero_valid   = 1U;
    s_ax.forbid_dir   = 0U;
    s_ax.zero_armed   = 1U;
    s_ax.over_refused = 0U;
    rt_kprintf("[Axis] zero <- ABS: raw=%ld tube_abs=%ld zero_raw=%ld\n",
               (long)raw, (long)tube_abs_x10, (long)s_ax.zero_raw_x10);
}

void swing_axis_stop(void)
{
    s_ax.stop_req     = 1U;

    /* 【B1】松手/主动停止 = 放弃接管，回到正常"减速→锁闸"路径。
     * 序列中止时由 seq 侧判断"手动键还按着"并跳过本函数，见 seq_action_stop_ex。 */
    s_ax.manual_resume = 0U;

    if ((s_ax.state == SWING_AXIS_WAIT_BRAKE) ||
        (s_ax.state == SWING_AXIS_ALIGN) ||
        (s_ax.state == SWING_AXIS_GATE)) {
        Foc_Proc_Abort();
        Foc_Run_SetMode(FOC_RUN_IDLE);
        (void)hw_brake_lock(&g_swing_brake);
        s_ax.state = SWING_AXIS_LOCK_WAIT;
        s_ax.pending = 0U;
        return;
    }

    if (s_ax.state == SWING_AXIS_POSITION) {
        /* 【2026-12-05】手动 jog 长按中松开/反向/双按：
         * 用"当前实际速度 + 当前 dec"算预测停车点，目标 = 当前角 + 刹车距离。
         * 这样不会继续跑到旧的 lead（例如 103°），而是按物理可停的距离收口。
         * 只对手动 CONT 生效：
         *   - 短按 STEP 保持固定的 1° 目标；
         *   - 绝对移动保持原目标；
         *   - 过零截停已经把目标钳到 0，不再改写。 */
        if ((s_ax.abs_mode == 0U) &&
            (s_ax.jog_phase != 0U) &&
            (s_ax.zero_stopped == 0U) &&
            ((s_ax.dir == SWING_AXIS_DIR_LEFT) ||
             (s_ax.dir == SWING_AXIS_DIR_RIGHT))) {
            int32_t cur = axis_tube_x10();
            int32_t d   = axis_stop_dist_x10(fabsf(g_spd_filt_rpm));
            int32_t target;

            if (d > 0) {
                d += AXIS_STOP_MARGIN_X10;
                target = (s_ax.dir == SWING_AXIS_DIR_LEFT) ? (cur - d) : (cur + d);
            } else {
                /* 已经接近静止：直接以当前位置为目标，避免低速蠕行到旧 lead */
                target = cur;
            }

            /* 限位内才改写；越限/无基准时保持原目标 */
            if (axis_admit_target(cur, s_ax.dir, &target) != 0U) {
                axis_commit_target(target, "stop");
            }
        }

        s_ax.state = SWING_AXIS_STOPPING;   /* 走完最后一个增量再锁 */
        s_ax.stop_tick = rt_tick_get();
        return;
    }

    if (s_ax.state == SWING_AXIS_IDLE) {
        s_ax.pending = 0U;
        if (hw_brake_get_state(&g_swing_brake) != BRAKE_STATE_LOCKED) {
            (void)hw_brake_lock(&g_swing_brake);
            s_ax.state = SWING_AXIS_LOCK_WAIT;
        }
    }
}

void swing_axis_abort(void)
{
    Foc_Proc_Abort();
    Foc_Run_SetMode(FOC_RUN_IDLE);
    (void)hw_brake_lock(&g_swing_brake);

    /* 【2026-12-05】故障收尾把"本次动作上下文"一并复位：
     *   abs_mode / abs_target —— 下次手动动作不能再去追一键的旧目标；
     *   manual_resume        —— 故障不保留接管；
     *   zero_pending/wait_zero —— 未消费的零点请求作废，否则下一次
     *                            进 POSITION 会先等零点、目标停在旧值。 */
    axis_drop_abs_context("abort");
    s_ax.manual_resume = 0U;
    s_ax.zero_pending  = 0U;
    s_ax.wait_zero     = 0U;

    s_ax.state   = SWING_AXIS_FAULT;
    s_ax.pending = 0U;
    s_ax.stop_req = 1U;
    rt_kprintf("[Axis] ABORT: FOC IDLE + brake lock\n");
}

/* 【H1-B】中止绝对移动：目标改成当前角，就地减速停。
 * 用于序列超时/中断 —— 不能像正常完成那样继续跑到目标位。 */
void swing_axis_abort_move(void)
{
    /* 【2026-12-05】无条件丢弃绝对目标。
     * 原来只在 state==POSITION 时清 abs_mode，若一键在 WAIT_BRAKE /
     * ALIGN / GATE / STOPPING 阶段被中止，abs_mode 与 abs_target_x10
     * 会一直留着，下一次手动动作就可能"按哪个方向都追旧目标"。
     * 这里先作废目标，再按当前状态决定是否"就地保持"。 */
    axis_drop_abs_context("abort_move");

    if (s_ax.state == SWING_AXIS_POSITION) {
        axis_commit_target(axis_tube_x10(), "abrt");
        rt_kprintf("[Axis] abort move: hold at %ld x10\n",
                   (long)s_ax.last_target_x10);
    }
    swing_axis_stop();
}

/* ============================================================
 * 50ms tick
 * ============================================================ */
void swing_axis_tick(void)
{
    uint32_t elapsed_ms;
    hw_brake_state_t bst;

    elapsed_ms = (uint32_t)((rt_tick_get() - s_ax.cmd_tick) *
                            1000U / RT_TICK_PER_SECOND);

    /* 【H1-B】编码器故障一票否决，覆盖"一键/绝对目标"路径：
     * 一键不走 swing 状态机（SM 停在 IDLE），所以上面 swing_actions 的
     * 运动中守卫管不到这里，必须在轴层自己看。 */
    if ((g_swing_obj.ctx.encoder_fault != 0U) &&
        ((s_ax.state == SWING_AXIS_ALIGN) ||
         (s_ax.state == SWING_AXIS_GATE) ||
         (s_ax.state == SWING_AXIS_POSITION))) {
        rt_kprintf("[Axis] encoder fault: abort\n");
        (void)Protect_SetBit(PRT_F_ENCODER_FAULT);
        swing_axis_abort();
        return;
    }

    /* 每拍刷新：越限禁向 + 过零截停重新武装（2026-11-24） */
    axis_refresh_guard();

    switch (s_ax.state) {
    case SWING_AXIS_WAIT_BRAKE:
        bst = hw_brake_get_state(&g_swing_brake);
        if (bst == BRAKE_STATE_UNLOCKED) {
            if (Foc_Proc_IsBusy() == false) {
                /* 【2026-12-01】不再做一点式对齐：电角度由开机 ABS_CAL 恢复或
                 * `focmode 3` 保证，ABZ 实时跟踪转子，每次起动强拖 200ms
                 * 既慢又会让转子被拖一下。起动延迟 500ms → 约 250ms（只剩抱闸）。 */
                rt_kprintf("[Axis] start -> POSITION @%lums\n",
                           (unsigned long)elapsed_ms);
                axis_enter_position();
            }
        } else if (bst == BRAKE_STATE_FAULT) {
            rt_kprintf("[Axis] brake FAULT in WAIT_BRAKE\n");
            (void)Protect_SetBit(PRT_F_BRAKE_FAULT);
            swing_axis_abort();
        }
        break;

    case SWING_AXIS_POSITION:
        if (s_ax.stop_req != 0U) {
            /* 【2026-12-01 修】进 STOPPING 必须重置计时器。
             *
             * 过零截停（axis_zero_stop_guard）只置 stop_req，不走
             * swing_axis_stop()，所以这里不刷 stop_tick 的话，下面 STOPPING
             * 的 5 s 超时算的是"距离上一次松手过了多久"，第一拍就可能判超时
             * → Foc IDLE（全低）+ 强制锁闸，轴在半路被硬停，再靠惯性滑一段。
             * 实测：180°→0° 长按，钳位在 17.9° 后 100 ms 就断电，最后停在 10.8°。 */
            s_ax.stop_tick = rt_tick_get();
            s_ax.state = SWING_AXIS_STOPPING;
            break;
        }
        if (s_ax.wait_zero != 0U) {
            if (g_pos_zero_req == 0U) {
                s_ax.wait_zero = 0U;
                axis_set_initial_target();
                rt_kprintf("[Axis] position zero consumed, target=%ld\n",
                           (long)s_ax.last_target_x10);
            }
            break;
        }
        s_ax.tick_div++;
        if (s_ax.tick_div >= AXIS_TARGET_DIV) {
            s_ax.tick_div = 0U;
            axis_update_target();
        }
        break;

    case SWING_AXIS_STOPPING:
        /* 【2026-11-24 / B3】FOC 已不在位置环（如 focmode 1 / 手动切了模式）时，
         * 位置环永远不会给 in_pos —— 直接锁闸，不再白等 5 s 超时。 */
        if (Foc_Run_GetMode() != FOC_RUN_POSITION) {
            int foc_mode = (int)Foc_Run_GetMode();

            (void)Protect_SetBit(PRT_F_FOC_MODE_LOST);
            Foc_Run_SetMode(FOC_RUN_IDLE);
            (void)hw_brake_lock(&g_swing_brake);
            s_ax.manual_resume = 0U;
            s_ax.state = SWING_AXIS_LOCK_WAIT;
            rt_kprintf("[Axis] stop: FOC mode=%d, lock now @%ld x10\n",
                       foc_mode, (long)axis_tube_x10());
            break;
        }
        if ((g_pos_in_pos != 0U) &&
            (fabsf(g_spd_filt_rpm) <= g_pos_v_inpos_rpm)) {
            Foc_Run_SetMode(FOC_RUN_IDLE);
            if (s_ax.manual_resume != 0U) {
                /* 【B1】手动接管：停稳后不锁闸，重新对齐再按手动方向 jog。
                 * 起动计时从接管时刻重算（此时已过了减速那段）。 */
                s_ax.state     = SWING_AXIS_WAIT_BRAKE;
                s_ax.stop_req  = 0U;
                s_ax.cmd_tick  = rt_tick_get();
                s_ax.tick_div  = 0U;
                rt_kprintf("[Axis] takeover: stopped @%ld, re-align for jog\n",
                           (long)axis_tube_x10());
            } else {
                (void)hw_brake_lock(&g_swing_brake);
                s_ax.state = SWING_AXIS_LOCK_WAIT;
                rt_kprintf("[Axis] stopped @%ld x10, brake lock\n",
                           (long)axis_tube_x10());
            }
        } else if ((rt_tick_get() - s_ax.stop_tick) >=
                   rt_tick_from_millisecond(s_ax.stop_timeout_ms)) {
            /* 位置环没有给出 in_pos（无电流环/编码器异常）：超时强制收口。
             * 接管也不能带着转去对齐 —— 放弃接管、锁闸，让操作员重按。 */
            (void)Protect_SetBit(PRT_F_STOP_TIMEOUT);
            Foc_Run_SetMode(FOC_RUN_IDLE);
            (void)hw_brake_lock(&g_swing_brake);
            if (s_ax.manual_resume != 0U) {
                s_ax.manual_resume = 0U;
                rt_kprintf("[Axis] takeover dropped: stop timeout, force lock\n");
            }
            s_ax.state = SWING_AXIS_LOCK_WAIT;
            rt_kprintf("[Axis] stop timeout, force lock @%ld x10\n",
                       (long)axis_tube_x10());
        }
        break;

    case SWING_AXIS_LOCK_WAIT:
        if (hw_brake_get_state(&g_swing_brake) == BRAKE_STATE_LOCKED) {
            s_ax.state   = SWING_AXIS_IDLE;
            s_ax.pending = 0U;
        }
        break;

    case SWING_AXIS_FAULT:
    case SWING_AXIS_IDLE:
    default:
        break;
    }
}

/* ============================================================
 * t_axis zero
 * ============================================================ */
void swing_axis_zero_here(void)
{
    int32_t raw;

    if (s_ax.state != SWING_AXIS_IDLE) {
        rt_kprintf("[Axis] zero refused: state=%s\n",
                   swing_axis_state_name(s_ax.state));
        return;
    }

    raw = axis_raw_x10();
    s_ax.zero_raw_x10 = raw;
    s_ax.zero_valid   = 1U;
    s_ax.zero_pending = 1U;
    s_ax.forbid_dir   = 0U;
    s_ax.zero_armed   = 1U;     /* 置零后重新允许一次过零截停 */

    /* 同步 swing_angle（t_swing 也归零），位置环零点在首次进 POSITION 时消费 */
    swing_angle_calibrate(&g_swing_angle, raw);
    axis_commit_target(0, "zero");

    rt_kprintf("[Axis] zero: raw=%ld, tube=0.0deg, pos_zero_pending=1\n",
               (long)raw);
}

/* ============================================================
 * t_axis move（H1-B 预留，H1-A 用来验证换算）
 * ============================================================ */
int32_t swing_axis_move_to(int32_t angle_x10)
{
    int32_t cur;

    /* 【2026-12-05】手动接管窗口内拒绝一键重定向。
     * ------------------------------------------------------------
     * 竞争场景：一键运行中操作员按下方向键 → prepare() 走 takeover
     * （abs_mode=0 / dir=按键 / manual_resume=1 / state=STOPPING），
     * 若序列下一步的 SWING_MOVE_TO 在这之后执行，会命中下面的
     * POSITION/STOPPING 重定向分支，把 abs_mode 和 dir 一起改回
     * 一键的目标 —— 表现为"按右却朝一键那一侧跑"。
     * 接管期间由 jog 独占，一键必须等操作员松手后重新触发。 */
    if (s_ax.manual_resume != 0U) {
        rt_kprintf("[Axis] move refused: manual takeover in progress\n");
        return -3;
    }

    /* 【测功模式】没有软限位，绝对目标会一路怼到机械死点 → 一律拒绝。
     * 测功只用单步点动，本来也不需要一键。 */
    if (g_bench_nolimit != 0U) {
        rt_kprintf("[Axis] move refused: dyno mode (no soft limit)\n");
        return -2;
    }

    /* 【2026-11-24】编码器故障时禁止绝对定位（一键/校准都走这里） */
    if (g_swing_obj.ctx.encoder_fault != 0U) {
        rt_kprintf("[Axis] move refused: encoder fault\n");
        return -5;
    }
    if (s_ax.zero_valid == 0U) {
        return -1;
    }
    if (!sys_mode_allows_swing_motion()) {
        return -4;
    }
    if ((angle_x10 < AXIS_LIMIT_LEFT_X10) ||
        (angle_x10 > AXIS_LIMIT_RIGHT_X10)) {
        return -2;
    }

    cur = axis_tube_x10();

    /* 【P1 / 2026-11-25】一键 A→B 抢占：轴已经在位置环里时直接重定向，
     * 不要再返回 -3（“忙”），否则 B 会停在按下 B 的时刻位置。
     * 覆盖 POSITION / STOPPING（FOC 仍在 POSITION 的情况）。 */
    if (((s_ax.state == SWING_AXIS_POSITION) ||
         (s_ax.state == SWING_AXIS_STOPPING)) &&
        (Foc_Run_GetMode() == FOC_RUN_POSITION)) {
        s_ax.abs_mode       = 1U;
        s_ax.abs_target_x10 = angle_x10;
        s_ax.dir  = (angle_x10 >= cur) ? SWING_AXIS_DIR_RIGHT : SWING_AXIS_DIR_LEFT;
        s_ax.pending       = 1U;
        s_ax.stop_req      = 0U;
        s_ax.tick_div      = 0U;
        s_ax.cmd_tick      = rt_tick_get();
        s_ax.state         = SWING_AXIS_POSITION;
        axis_commit_target(angle_x10, "move");
        rt_kprintf("[Axis] retarget -> %ld x10 (cur=%ld)\n",
                   (long)angle_x10, (long)cur);
        return 0;
    }

    /* 起步/对齐/门限阶段：只更新绝对目标，状态机继续推进 */
    if ((s_ax.state == SWING_AXIS_WAIT_BRAKE) ||
        (s_ax.state == SWING_AXIS_ALIGN) ||
        (s_ax.state == SWING_AXIS_GATE)) {
        s_ax.abs_mode       = 1U;
        s_ax.abs_target_x10 = angle_x10;
        s_ax.dir  = (angle_x10 >= cur) ? SWING_AXIS_DIR_RIGHT : SWING_AXIS_DIR_LEFT;
        s_ax.pending  = 1U;
        s_ax.stop_req = 0U;
        s_ax.cmd_tick = rt_tick_get();
        if ((s_ax.state == SWING_AXIS_WAIT_BRAKE) &&
            (hw_brake_get_state(&g_swing_brake) != BRAKE_STATE_UNLOCKED)) {
            (void)hw_brake_unlock(&g_swing_brake);
        }
        rt_kprintf("[Axis] retarget (pending) -> %ld x10\n", (long)angle_x10);
        return 0;
    }

    if ((s_ax.state != SWING_AXIS_IDLE) &&
        (s_ax.state != SWING_AXIS_LOCK_WAIT)) {
        return -3;
    }

    s_ax.abs_mode      = 1U;
    s_ax.abs_target_x10 = angle_x10;
    s_ax.dir = (angle_x10 >= cur) ? SWING_AXIS_DIR_RIGHT : SWING_AXIS_DIR_LEFT;
    s_ax.pending  = 1U;
    s_ax.stop_req = 0U;
    s_ax.tick_div = 0U;
    s_ax.cmd_tick = rt_tick_get();
    s_ax.state    = SWING_AXIS_WAIT_BRAKE;

    if (hw_brake_get_state(&g_swing_brake) != BRAKE_STATE_UNLOCKED) {
        (void)hw_brake_unlock(&g_swing_brake);
    }
    return 0;
}

/* ============================================================
 * t_axis 命令
 * ============================================================ */
static void axis_print_stat(void)
{
    rt_kprintf("\n======== AXIS (H1-A) ========\n");
    rt_kprintf("state    : %s\n", swing_axis_state_name(s_ax.state));
    rt_kprintf("dir      : %s   pending=%u zero=%u\n",
               (s_ax.dir == SWING_AXIS_DIR_LEFT) ? "LEFT" :
               ((s_ax.dir == SWING_AXIS_DIR_RIGHT) ? "RIGHT" : "-"),
               (unsigned)s_ax.pending, (unsigned)s_ax.zero_valid);
    rt_kprintf("brake    : %s\n", brake_name(hw_brake_get_state(&g_swing_brake)));
    rt_kprintf("angle    : %ld x10 (%ld mdeg) raw=%ld zero=%ld\n",
               (long)axis_tube_x10(), (long)(axis_tube_x10() * 100),
               (long)axis_raw_x10(), (long)s_ax.zero_raw_x10);
    rt_kprintf("target   : last=%ld abs=%ld abs_mode=%u\n",
               (long)s_ax.last_target_x10, (long)s_ax.abs_target_x10,
               (unsigned)s_ax.abs_mode);
    rt_kprintf("pos_rev  : fb_x100=%ld target_x100=%ld in_pos=%u\n",
               (long)(g_pos_fb_rev * 100.0f * CFG_FOC_POS_SIGN),
               (long)(g_pos_target_rev * 100.0f * CFG_FOC_POS_SIGN), (unsigned)g_pos_in_pos);
    rt_kprintf("loop     : rpm=%ld vmax=%ld step_x10=%ld\n",
               (long)g_spd_filt_rpm, (long)g_pos_v_max_rpm,
               (long)axis_step_x10());
    rt_kprintf("foc      : mode=%d aligned=%u busy=%u\n",
               (int)Foc_Run_GetMode(), (unsigned)g_motor_is_aligned,
               (unsigned)(Foc_Proc_IsBusy() ? 1U : 0U));
    rt_kprintf("=============================\n");
}

/* ============================================================
 * t_axis：位置环参数覆盖（2026-11-24 / 方案 A）
 * ============================================================ */
static void axis_ovr_show(void)
{
    int32_t vmax_jog  = (s_ovr.mask & AXIS_OVR_VMAX)  ? s_ovr.vmax  : PDEF_AXIS_VMAX_JOG;
    int32_t vmax_abs  = (s_ovr.mask & AXIS_OVR_VMAX)  ? s_ovr.vmax  : PDEF_AXIS_VMAX_ABS;
    int32_t accel_step = PDEF_AXIS_ACCEL_JOG_STEP;
    int32_t accel_jog = (s_ovr.mask & AXIS_OVR_ACCEL) ? s_ovr.accel : PDEF_AXIS_ACCEL_JOG_CONT;
    int32_t accel_abs = (s_ovr.mask & AXIS_OVR_ACCEL) ? s_ovr.accel : PDEF_AXIS_ACCEL_ABS;
    int32_t dec_jog   = (s_ovr.mask & AXIS_OVR_DEC)   ? s_ovr.dec   : PDEF_AXIS_DEC_JOG;
    int32_t dec_abs   = (s_ovr.mask & AXIS_OVR_DEC)   ? s_ovr.dec   : PDEF_AXIS_DEC_ABS;
    int32_t iqlim     = (s_ovr.mask & AXIS_OVR_IQLIM) ? s_ovr.iqlim : PDEF_AXIS_IQ_LIMIT_MA;

    rt_kprintf("[Axis] loop: vmax jog=%ld abs=%ld rpm | accel step=%ld jog=%ld abs=%ld rpm/s | dec jog=%ld abs=%ld rpm/s | iqlim=%ld mA\n",
               (long)vmax_jog, (long)vmax_abs,
               (long)accel_step, (long)accel_jog, (long)accel_abs,
               (long)dec_jog, (long)dec_abs, (long)iqlim);
    rt_kprintf("[Axis] override: mask=0x%X vmax=%ld iqlim=%ld accel=%ld dec=%ld (0=未覆盖)\n",
               (unsigned)s_ovr.mask,
               (long)((s_ovr.mask & AXIS_OVR_VMAX)  ? s_ovr.vmax  : 0),
               (long)((s_ovr.mask & AXIS_OVR_IQLIM) ? s_ovr.iqlim : 0),
               (long)((s_ovr.mask & AXIS_OVR_ACCEL) ? s_ovr.accel : 0),
               (long)((s_ovr.mask & AXIS_OVR_DEC)   ? s_ovr.dec   : 0));
    rt_kprintf("[Axis] active now: vmax=%ld%s accel=%ld dec=%ld speed_decel=%ld iqlim=%ld | spd_max=%ld\n",
               (long)g_pos_v_max_rpm,
               (g_pos_v_max_rpm > g_spd_target_max_rpm + 0.5f) ? "(!)" : "",
               (long)g_spd_accel_rpm_s,
               (long)g_pos_dec_rpm_s, (long)g_spd_decel_rpm_s,
               (long)g_pos_iq_limit_ma,
               (long)g_spd_target_max_rpm);

    /* 【2026-12-05】静默钳位提醒：Foc_Speed_Task20k() 里 target 会被
     * g_spd_target_max_rpm 砍掉，这里把它显式说出来。 */
    if (g_pos_v_max_rpm > g_spd_target_max_rpm + 0.5f) {
        rt_kprintf("[Axis] WARN: vmax=%ld > spd_max=%ld, actual capped at %ld\n",
                   (long)g_pos_v_max_rpm, (long)g_spd_target_max_rpm,
                   (long)g_spd_target_max_rpm);
        rt_kprintf("[Axis]       to lift: t_cfg set prot_spd_max_rpm %ld save, then reset\n",
                   (long)g_pos_v_max_rpm);
    }
}

static void axis_ovr_set(const char *name, int32_t val)
{
    if (strcmp(name, "vmax") == 0) {
        if (val == 0) {
            s_ovr.mask &= (uint8_t)~AXIS_OVR_VMAX;
        } else if ((val >= 100) && (val <= 6000)) {
            s_ovr.mask |= AXIS_OVR_VMAX;
            s_ovr.vmax = val;

            /* 【2026-12-05】超过速度环上限时明确告警，但不拒绝：
             * 允许"先设 3000、再去改 prot_spd_max_rpm"两步操作。
             * 真正的钳位在 Foc_Speed_Task20k()，那里是 ISR，不能打印。 */
            if ((float)val > g_spd_target_max_rpm + 0.5f) {
                rt_kprintf("[Axis] WARN: vmax=%ld > spd_max=%ld -> actual limited to %ld\n",
                           (long)val, (long)g_spd_target_max_rpm,
                           (long)g_spd_target_max_rpm);
                rt_kprintf("[Axis]       to lift: t_cfg set prot_spd_max_rpm %ld save, then reset\n",
                           (long)val);
            }
        } else {
            rt_kprintf("[Axis] vmax out of range (100..6000, 0=default)\n");
            return;
        }
    } else if (strcmp(name, "iqlim") == 0) {
        if (val == 0) {
            s_ovr.mask &= (uint8_t)~AXIS_OVR_IQLIM;
        } else if ((val >= 100) && (val <= 60000)) {
            /* 【2026-12-03】上限由 6000 提到 60000：
             * 原 6A 是小电机遗留值，装不下本机额定 37A。
             * 上限与 sys_config 的 CFG_ID_AXIS_IQ_LIMIT_MA(100~60000) 对齐。 */
            s_ovr.mask |= AXIS_OVR_IQLIM;
            s_ovr.iqlim = val;
        } else {
            rt_kprintf("[Axis] iqlim out of range (100..60000, 0=default)\n");
            return;
        }
    } else if (strcmp(name, "accel") == 0) {
        if (val == 0) {
            s_ovr.mask &= (uint8_t)~AXIS_OVR_ACCEL;
        } else if ((val >= 100) && (val <= 20000)) {
            s_ovr.mask |= AXIS_OVR_ACCEL;
            s_ovr.accel = val;
        } else {
            rt_kprintf("[Axis] accel out of range (100..20000, 0=default)\n");
            return;
        }
    } else if (strcmp(name, "dec") == 0) {
        if (val == 0) {
            s_ovr.mask &= (uint8_t)~AXIS_OVR_DEC;
        } else if ((val >= 100) && (val <= 20000)) {
            s_ovr.mask |= AXIS_OVR_DEC;
            s_ovr.dec = val;
        } else {
            rt_kprintf("[Axis] dec out of range (100..20000, 0=default)\n");
            return;
        }
    } else {
        return;
    }

    rt_kprintf("[Axis] %s -> %ld (next move takes effect; use 't_axis save' to persist)\n",
               name, (long)val);
    axis_ovr_show();
}

static void axis_ovr_save(void)
{
    (void)sys_config_set_i32(CFG_ID_AXIS_VMAX_RPM,
                             (s_ovr.mask & AXIS_OVR_VMAX) ? s_ovr.vmax : 0);
    (void)sys_config_set_i32(CFG_ID_AXIS_IQ_LIMIT_MA,
                             (s_ovr.mask & AXIS_OVR_IQLIM) ? s_ovr.iqlim : 0);
    (void)sys_config_set_i32(CFG_ID_AXIS_ACCEL_RPM_S,
                             (s_ovr.mask & AXIS_OVR_ACCEL) ? s_ovr.accel : 0);
    (void)sys_config_set_i32(CFG_ID_AXIS_DEC_RPM_S,
                             (s_ovr.mask & AXIS_OVR_DEC) ? s_ovr.dec : 0);

    if (sys_config_save() == 0) {
        rt_kprintf("[Axis] loop params saved to slow region (reboot to apply)\n");
    } else {
        rt_kprintf("[Axis] loop params save FAILED\n");
    }
}

static void cmd_t_axis(int argc, char **argv)
{
    if (argc < 2) {
        axis_print_stat();
        return;
    }

    if (strcmp(argv[1], "stat") == 0) {
        axis_print_stat();
        return;
    }

    if (strcmp(argv[1], "zero") == 0) {
        swing_axis_zero_here();
        return;
    }

    if (strcmp(argv[1], "stop") == 0) {
        swing_axis_stop();
        rt_kprintf("[Axis] stop requested\n");
        return;
    }

    /* ---- 位置环参数覆盖（2026-11-24 / 方案 A） ---- */
    if (strcmp(argv[1], "show") == 0) {
        axis_ovr_show();
        return;
    }
    if ((strcmp(argv[1], "vmax")  == 0) ||
        (strcmp(argv[1], "iqlim") == 0) ||
        (strcmp(argv[1], "accel") == 0) ||
        (strcmp(argv[1], "dec")   == 0)) {
        if (sys_cap_require(SYS_CAP_DIAG_WRITE, "t_axis set") == 0U) {
            return;
        }
        if (argc < 3) {
            rt_kprintf("usage: t_axis %s <value>  (0 = default)\n", argv[1]);
            return;
        }
        axis_ovr_set(argv[1], (int32_t)atoi(argv[2]));
        return;
    }
    if (strcmp(argv[1], "save") == 0) {
        if (sys_cap_require(SYS_CAP_DIAG_WRITE, "t_axis save") == 0U) {
            return;
        }
        axis_ovr_save();
        return;
    }

    if ((strcmp(argv[1], "jog") == 0) && (argc >= 4)) {
        uint8_t dir;
        int32_t ms = atoi(argv[3]);
        uint32_t t0;

        if (strcmp(argv[2], "left") == 0) {
            dir = SWING_AXIS_DIR_LEFT;
        } else if (strcmp(argv[2], "right") == 0) {
            dir = SWING_AXIS_DIR_RIGHT;
        } else {
            rt_kprintf("usage: t_axis jog left|right <ms>\n");
            return;
        }
        if (ms < 100) ms = 100;
        if (ms > 30000) ms = 30000;

        swing_axis_prepare(dir);
        if (swing_axis_start() == 0U) {
            s_ax.state   = SWING_AXIS_IDLE;
            s_ax.pending = 0U;
            return;
        }
        t0 = rt_tick_get();
        while ((rt_tick_get() - t0) < rt_tick_from_millisecond((rt_tick_t)ms)) {
            rt_thread_mdelay(50);
        }
        swing_axis_stop();
        {
            uint32_t t1 = rt_tick_get();
            while ((rt_tick_get() - t1) < rt_tick_from_millisecond(8000U)) {
                if (s_ax.state == SWING_AXIS_IDLE) {
                    break;
                }
                rt_thread_mdelay(50);
            }
        }
        rt_kprintf("[Axis] jog %s %ldms done, state=%s angle_x10=%ld\n",
                   (dir == SWING_AXIS_DIR_LEFT) ? "left" : "right", (long)ms,
                   swing_axis_state_name(s_ax.state), (long)axis_tube_x10());
        return;
    }

    if ((strcmp(argv[1], "move") == 0) && (argc >= 3)) {
        int32_t target = atoi(argv[2]);
        int32_t rc = swing_axis_move_to(target);
        uint8_t reached = 0U;

        if (rc != 0) {
            rt_kprintf("[Axis] move %ld refused: rc=%ld\n",
                       (long)target, (long)rc);
            return;
        }

        {
            uint32_t t0 = rt_tick_get();
            while ((rt_tick_get() - t0) < rt_tick_from_millisecond(TCFG_AXIS_JOG_WAIT_MS)) {
                if ((s_ax.state == SWING_AXIS_POSITION) &&
                    (g_pos_in_pos != 0U)) {
                    reached = 1U;
                    break;
                }
                if ((s_ax.state == SWING_AXIS_FAULT) ||
                    (s_ax.state == SWING_AXIS_IDLE)) {
                    break;
                }
                rt_thread_mdelay(50);
            }
        }
        swing_axis_stop();
        {
            uint32_t t1 = rt_tick_get();
            while ((rt_tick_get() - t1) < rt_tick_from_millisecond(8000U)) {
                if (s_ax.state == SWING_AXIS_IDLE) {
                    break;
                }
                rt_thread_mdelay(50);
            }
        }
        rt_kprintf("[Axis] move %ld -> state=%s angle_x10=%ld reached=%u\n",
                   (long)target, swing_axis_state_name(s_ax.state),
                   (long)axis_tube_x10(), (unsigned)reached);
        return;
    }

    rt_kprintf("usage: t_axis [stat|show|zero|stop|jog left|right <ms>|move <x10>]\n");
    rt_kprintf("       t_axis vmax|iqlim|accel|dec <value>   (0=default, next move)\n");
    rt_kprintf("       t_axis save                          (write slow region)\n");
}

MSH_CMD_EXPORT_ALIAS(cmd_t_axis, t_axis, H1-A swing axis: stat/show/zero/jog/move/stop + loop params);
