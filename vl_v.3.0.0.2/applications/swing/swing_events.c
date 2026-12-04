/**
 * @file    swing_events.c
 * @brief   回转位置变化 → 事件投递
 */

#include "swing_events.h"
#include "app_event.h"
#include "framework/state_engine/sm_assert.h"
#include "../service/input_sim.h"       /* g_bench_nolimit：测功模式不投限位事件 */

/* ============================================================
 * 位置变化回调函数
 * ============================================================ */
static void swing_on_position_change(swing_position_t old_pos,
                                    swing_position_t new_pos)
{
    /* 【测功模式】第三层软限位在这里：角度越过 +214/−99（限位触发点）时投
     * SWING_EVT_LIMIT_*_REACHED，状态机会从 RUNNING 跳 LOCKING。
     * 测功要求连续转，所以整类事件都不投。
     * 注意：位置分类（determine_position）本身仍在跑，t_swing 会显示
     * RIGHT_LIMIT/LEFT_LIMIT，但那只是显示，不会停轴。 */
    if (g_bench_nolimit != 0U) {
        return;
    }

    /* 过零停车统一由轴层 axis_zero_stop_guard() 处理；
     * 本回调只保留限位 / 限位清除两类事件。
     * 另注：限位触发点为 +214.0° / -99.0°（电子限位 216/−101 减 2° 容差）。 */

    /* 进入左限位 */
    if (new_pos == SWING_POS_LEFT_LIMIT) {
        post_event(SWING_EVT_LIMIT_LEFT_REACHED);
        return;
    }

    /* 进入右限位 */
    if (new_pos == SWING_POS_RIGHT_LIMIT) {
        post_event(SWING_EVT_LIMIT_RIGHT_REACHED);
        return;
    }

    /* 从限位/零位回到中间位 */
    if (new_pos == SWING_POS_MIDDLE) {
        if (old_pos == SWING_POS_LEFT_LIMIT ||
            old_pos == SWING_POS_RIGHT_LIMIT ||
            old_pos == SWING_POS_ZERO) {
            post_event(SWING_EVT_LIMIT_CLEARED);
        }
        return;
    }
}

/* ============================================================
 * 初始化并绑定事件
 * ============================================================ */
void swing_angle_init_with_events(swing_angle_t *angle,
                                 int32_t encoder_zero_offset,
                                 swing_encoder_getter_t getter,
                                 void *user_data)
{
    swing_angle_init(angle, encoder_zero_offset, getter, user_data);
    angle->on_position_change = swing_on_position_change;
}
