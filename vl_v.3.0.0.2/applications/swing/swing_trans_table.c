/**
 * @file    swing_trans_table.c
 * @brief   回转控制状态机转移表 + 函数表 + 配置
 */

/* ============================================================
 * 【引擎非周期调度 / 用户 2026-11-14 19:08 明确】
 *   本表只在「上游判定匹配到事件、并经 control_object_process()
 *   同步投递」时被查询一次；引擎不跑 tick、不轮询。
 *   50ms 周期逻辑走 app_main.c:131-155 的显式 *_act_tick_check()，
 *   与本表无关。
 *
 * 【自转移行 = 显式忽略 / 用户 18:45 裁定 D2 为设计选择】
 *   表内 target == cur_state 的行（含 EVT_TICK_50MS）表示
 *   「状态未改变，状态机不需要更新」，引擎短路不执行 enter/exit。
 *   这些行不会被周期事件驱动，保留仅为声明意图，请勿当作
 *   「每拍会执行一次」的回调入口。
 * ============================================================ */

#include "swing_control.h"
#include "swing_actions.h"
#include "app_event.h"
#include "framework/state_engine/state_engine.h"
#include <stddef.h>

/* ============================================================
 * 函数表
 * ============================================================ */
const StateFuncTable_t g_swing_func_table[] = {
    {H_STATE_IDLE,          swing_act_enter_idle,           NULL},
    {H_STATE_UNLOCKING,     swing_act_enter_unlocking,      NULL},
    {H_STATE_LEFT_RUNNING,  swing_act_enter_left_running,   swing_act_exit_left_running},
    {H_STATE_RIGHT_RUNNING, swing_act_enter_right_running,  swing_act_exit_right_running},
    {H_STATE_LOCKING,       swing_act_enter_locking,        NULL},
    {H_STATE_FAULT,         swing_act_enter_fault,          NULL},
};
const uint16_t g_swing_func_table_size = sizeof(g_swing_func_table) / sizeof(g_swing_func_table[0]);

/* ============================================================
 * 跳转表
 * ============================================================ */
const StateJumpTable_t g_swing_jump_table[] = {
    /* ===== IDLE 状态 ===== */
    {H_STATE_IDLE,         SWING_EVT_LEFT_DOWN,            H_STATE_UNLOCKING},
    {H_STATE_IDLE,         SWING_EVT_RIGHT_DOWN,           H_STATE_UNLOCKING},
    {H_STATE_IDLE,         SWING_EVT_ENCODER_FAULT,        H_STATE_FAULT},

    /* ===== UNLOCKING 状态 ===== */
    {H_STATE_UNLOCKING,    SWING_EVT_BRAKE_UNLOCKED_LEFT,  H_STATE_LEFT_RUNNING},
    {H_STATE_UNLOCKING,    SWING_EVT_BRAKE_UNLOCKED_RIGHT, H_STATE_RIGHT_RUNNING},
    {H_STATE_UNLOCKING,    SWING_EVT_BRAKE_FAULT,          H_STATE_FAULT},
    {H_STATE_UNLOCKING,    SWING_EVT_LEFT_UP,              H_STATE_LOCKING},
    {H_STATE_UNLOCKING,    SWING_EVT_RIGHT_UP,             H_STATE_LOCKING},
    {H_STATE_UNLOCKING,    EVT_TICK_50MS,                 H_STATE_UNLOCKING},

    /* ===== LEFT_RUNNING 状态 ===== */
    {H_STATE_LEFT_RUNNING, SWING_EVT_LEFT_UP,              H_STATE_LOCKING},
    {H_STATE_LEFT_RUNNING, SWING_EVT_RIGHT_DOWN,           H_STATE_LOCKING},   /* 互锁 */
    {H_STATE_LEFT_RUNNING, SWING_EVT_ZERO_REACHED,         H_STATE_LOCKING},   /* ⚠ 已无生产者（过零由轴层 axis_zero_stop_guard 处理），勿据此推断过零逻辑 */
    {H_STATE_LEFT_RUNNING, SWING_EVT_LIMIT_LEFT_REACHED,   H_STATE_LOCKING},
    {H_STATE_LEFT_RUNNING, SWING_EVT_ENCODER_FAULT,        H_STATE_FAULT},
    {H_STATE_LEFT_RUNNING, EVT_TICK_50MS,                 H_STATE_LEFT_RUNNING},

    /* ===== RIGHT_RUNNING 状态 ===== */
    {H_STATE_RIGHT_RUNNING, SWING_EVT_RIGHT_UP,            H_STATE_LOCKING},
    {H_STATE_RIGHT_RUNNING, SWING_EVT_LEFT_DOWN,           H_STATE_LOCKING},   /* 互锁 */
    {H_STATE_RIGHT_RUNNING, SWING_EVT_ZERO_REACHED,        H_STATE_LOCKING},   /* ⚠ 已无生产者（过零由轴层 axis_zero_stop_guard 处理），勿据此推断过零逻辑 */
    {H_STATE_RIGHT_RUNNING, SWING_EVT_LIMIT_RIGHT_REACHED, H_STATE_LOCKING},
    {H_STATE_RIGHT_RUNNING, SWING_EVT_ENCODER_FAULT,       H_STATE_FAULT},
    {H_STATE_RIGHT_RUNNING, EVT_TICK_50MS,                H_STATE_RIGHT_RUNNING},

    /* ===== LOCKING 状态 ===== */
    {H_STATE_LOCKING,       SWING_EVT_BRAKE_LOCKED,        H_STATE_IDLE},
    {H_STATE_LOCKING,       SWING_EVT_BRAKE_FAULT,         H_STATE_FAULT},
    {H_STATE_LOCKING,       EVT_TICK_50MS,                H_STATE_LOCKING},

    /* ===== FAULT 状态 =====
     *
     * 【2026-11-24 需求变更：编码器故障时**禁止一切回转动作**（含手动）】
     *
     * 旧口径 Q30-a（2026-11-10）"报编码器故障但不影响手动"**已作废**。
     * 理由：本机没有绝对基准，故障后角度不可信，手动仍可转意味着操作员在
     * 看不见真实角度的情况下把重载筒推向机械限位；撞限位/撞机构的代价
     * 高于"把机器锁在田里"的代价。用户 2026-11-24 明确改判。
     *
     * 因此：
     *   ① FAULT 态**不再保留** LEFT_DOWN / RIGHT_DOWN 跳转；
     *   ② swing_act_enter_unlocking() 里另有一道 encoder_fault 守卫，
     *      覆盖"只置标志、不进 FAULT"的台架注入路径（t_encfault）；
     *   ③ swing_axis_prepare/start 也各有一道守卫，三层一致。
     *
     * 退出路径只剩 ENCODER_FAULT_CLEAR（真实解算恢复，需要绝对基准/SPI）
     * 或断电重启。**当前无 SPI 时真机上不会自愈**，见业务.md §13.8。
     *
     * 序列动作（SWING_EVT_SEQ_*）本来就不开放；seq_check_precondition()
     * 里的 encoder_fault 判定仍有效，一键在校验阶段即被拒。
     */
    {H_STATE_FAULT,         SWING_EVT_ENCODER_FAULT_CLEAR, H_STATE_IDLE},
    {H_STATE_FAULT,         SWING_EVT_BRAKE_FAULT,         H_STATE_FAULT},
    {H_STATE_FAULT,         EVT_TICK_50MS,                H_STATE_FAULT},
};
const uint16_t g_swing_jump_table_size = sizeof(g_swing_jump_table) / sizeof(g_swing_jump_table[0]);

/* ============================================================
 * 配置
 * ============================================================ */
const StateMachineConfig_t g_swing_config = {
    .jump_table      = g_swing_jump_table,
    .jump_table_size = sizeof(g_swing_jump_table) / sizeof(g_swing_jump_table[0]),
    .func_table      = g_swing_func_table,
    .func_table_size = sizeof(g_swing_func_table) / sizeof(g_swing_func_table[0]),
    .init_state      = H_STATE_IDLE,
    .max_state       = H_STATE_MAX,
    .name            = "SwingSM"
};
