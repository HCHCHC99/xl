/**
 * @file    seq_config.c
 * @brief   序列配置表实例
 */

#include "seq_config.h"
#include <stddef.h>

/* ============================================================
 * 一键右中序列
 * 步骤：升+25° → 回转至+120° → 升+34°
 * ============================================================ */
static const seq_step_t g_steps_right_middle[] = {
    {
        /* 【B3】走到 25° 就关阀（lift 自己停），不再"开阀等条件" */
        .name       = "Raise to +25",
        .action     = SEQ_ACT_LIFT_MOVE_TO,
        .condition  = SEQ_COND_LIFT_GE,
        .target     = 250,
        .timeout_ms = 20000,
    },
    {
        /* 【B3】边转边升：回转 → +120 的同时，举升从 25 → 34。
         * 完成条件只看回转到位；举升继续由 supervisor 推到 34（keep_lift=1
         * 让步末不要关阀）。 */
        .name        = "Move to +120 (lift up to +34)",
        .action      = SEQ_ACT_SWING_MOVE_TO,
        .condition   = SEQ_COND_SWING_NEAR,
        .target      = 1200,
        .timeout_ms  = 30000,
        .keep_lift   = 1,
        .aux_action  = SEQ_ACT_LIFT_MOVE_TO,
        .aux_target  = 340,
    },
    {
        /* 等举升真正到 34°（回转先到就来这里等） */
        .name       = "Lift to +34",
        .action     = SEQ_ACT_DELAY,
        .condition  = SEQ_COND_LIFT_GE,
        .target     = 340,
        .timeout_ms = 15000,
    },
};

const seq_config_t g_seq_right_middle = {
    .name = "right_middle",
    .type = SEQ_TYPE_RIGHT_MIDDLE,
    .steps = g_steps_right_middle,
    .step_count = sizeof(g_steps_right_middle) / sizeof(g_steps_right_middle[0]),
    .default_timeout_ms = 30000,
};

/* ============================================================
 * 一键右后序列
 * 步骤：升+25° → 回转至+215° → 升+34°
 * ============================================================ */
static const seq_step_t g_steps_right_behind[] = {
    {
        .name       = "Raise to +25",
        .action     = SEQ_ACT_LIFT_MOVE_TO,
        .condition  = SEQ_COND_LIFT_GE,
        .target     = 250,
        .timeout_ms = 20000,
    },
    {
        /* 【B3】边转边升到 +34（同 right_middle） */
        .name        = "Move to +215 (lift up to +34)",
        .action      = SEQ_ACT_SWING_MOVE_TO,
        .condition   = SEQ_COND_SWING_NEAR,
        .target      = 2150,
        .timeout_ms  = 40000,
        .keep_lift   = 1,
        .aux_action  = SEQ_ACT_LIFT_MOVE_TO,
        .aux_target  = 340,
    },
    {
        .name       = "Lift to +34",
        .action     = SEQ_ACT_DELAY,
        .condition  = SEQ_COND_LIFT_GE,
        .target     = 340,
        .timeout_ms = 15000,
    },
};

const seq_config_t g_seq_right_behind = {
    .name = "right_behind",
    .type = SEQ_TYPE_RIGHT_BEHIND,
    .steps = g_steps_right_behind,
    .step_count = sizeof(g_steps_right_behind) / sizeof(g_steps_right_behind[0]),
    .default_timeout_ms = 30000,
};

/* ============================================================
 * 一键回位序列（【B3 / 2026-11-24】按用户口述重写）
 * 步骤：边转到 0° 边把举升降到 25° → 转到 0° 后才降到 0° → 保持 2 s
 * ------------------------------------------------------------
 * R2：举升进入 0~25° 的前提是回转 = 0°。所以第一步的 aux 目标只到 25°，
 * 第二步才允许往下走。回转已在 0° 时走 g_steps_home_at_zero（只下降）。
 * ============================================================ */
static const seq_step_t g_steps_home[] = {
    {
        /* 边转边降：回转 → 0，同时举升 34 → 25（aux 只到 25，不越 R2） */
        .name        = "Move to zero (lift down to +25)",
        .action      = SEQ_ACT_SWING_MOVE_TO,
        .condition   = SEQ_COND_SWING_NEAR,
        .target      = 0,
        .timeout_ms  = 40000,
        .keep_lift   = 1,
        .aux_action  = SEQ_ACT_LIFT_MOVE_TO,
        .aux_target  = 250,
    },
    {
        /* 回转已到 0°：允许继续降到 0°。
         * 用"开阀 + 条件"而不是 supervisor，是为了让阀在到 0° 后仍然通电，
         * 交给下一步保持 2 s（TC-ONE-010）。 */
        .name       = "Descend to zero",
        .action     = SEQ_ACT_LIFT_DOWN,
        .condition  = SEQ_COND_LIFT_NEAR,
        .target     = 0,
        .timeout_ms = 20000,
        .keep_lift  = 1,
    },
    {
        .name       = "Hold 2 seconds",
        .action     = SEQ_ACT_LIFT_HOLD,
        .condition  = SEQ_COND_TIME,
        .time_ms    = 2000,
        .timeout_ms = 5000,
    },
};

const seq_config_t g_seq_home = {
    .name = "home",
    .type = SEQ_TYPE_HOME,
    .steps = g_steps_home,
    .step_count = sizeof(g_steps_home) / sizeof(g_steps_home[0]),
    .default_timeout_ms = 30000,
};

/* ============================================================
 * 一键回位（回转已在零位）—— TC-ONE-011
 * ------------------------------------------------------------
 * 回转已在 0°±2° 时，禁止再"升 +25° → 转零 → 升 +34°"，
 * 否则会为了一个已经在目标位的动作把筒先举起来再放下。
 * 用例要求：仅执行下降，到位后保持 2 s 失电。
 * ============================================================ */
static const seq_step_t g_steps_home_at_zero[] = {
    {
        .name       = "Descend to zero",
        .action     = SEQ_ACT_LIFT_DOWN,
        .condition  = SEQ_COND_LIFT_NEAR,
        .target     = 0,
        .timeout_ms = 20000,
        .keep_lift  = 1,        /* 同 g_steps_home：保持 2 s 靠下一步 */
    },
    {
        .name       = "Hold 2 seconds",
        .action     = SEQ_ACT_LIFT_HOLD,
        .condition  = SEQ_COND_TIME,
        .time_ms    = 2000,
        .timeout_ms = 5000,
    },
};

const seq_config_t g_seq_home_at_zero = {
    .name = "home_at_zero",
    .type = SEQ_TYPE_HOME,
    .steps = g_steps_home_at_zero,
    .step_count = sizeof(g_steps_home_at_zero) / sizeof(g_steps_home_at_zero[0]),
    .default_timeout_ms = 30000,
};

/* ============================================================
 * 按类型查找
 * ============================================================ */
const seq_config_t* seq_config_find(seq_type_t type)
{
    switch (type) {
        case SEQ_TYPE_RIGHT_MIDDLE: return &g_seq_right_middle;
        case SEQ_TYPE_RIGHT_BEHIND: return &g_seq_right_behind;
        case SEQ_TYPE_HOME:         return &g_seq_home;
        default: return NULL;
    }
}

/* ============================================================
 * 回位专用：按当前回转角挑配置（TC-ONE-011）
 * ------------------------------------------------------------
 * |angle| <= SEQ_HOME_AT_ZERO_TOL_X10 视为"已在零位"，只做下降 + 保持。
 * 门限与引擎的 ctx->tolerance 默认值（20 = ±2°）保持一致，见
 * seq_engine_init()；这是操作语义上的"到位"，不是控制精度，故不进口参区。
 * TODO(batch4)：若现场需要调整，再随其它阈值一并迁移到 sys_config。
 * ============================================================ */
const seq_config_t* seq_config_find_home(int32_t swing_angle_x10)
{
    if ((swing_angle_x10 >= -SEQ_HOME_AT_ZERO_TOL_X10) &&
        (swing_angle_x10 <=  SEQ_HOME_AT_ZERO_TOL_X10)) {
        return &g_seq_home_at_zero;
    }
    return &g_seq_home;
}
