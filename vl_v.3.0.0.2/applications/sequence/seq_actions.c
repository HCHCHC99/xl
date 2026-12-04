/**
 * @file    seq_actions.c
 * @brief   序列动作执行实现
 */

#include "seq_actions.h"
#include "app_event.h"
#include "framework/state_engine/sm_assert.h"
#include "../lift/lift_control.h"   /* P7：HOLD 步观测举升阀输出 */
#include "../lift/lift_angle.h"     /* lift_angle_t / lift_angle_get_value */
#include "../swing/swing_angle.h"   /* swing_angle_t / swing_angle_get_value */
#include "../swing/swing_axis.h"    /* H1-B：一键回转走绝对目标 */
#include "../swing/swing_control.h" /* B1：手动接管判定要读按键状态 */
#include <stdlib.h>
#include <rtthread.h>

/* ============================================================
 * 内部辅助：获取角度值
 * ============================================================ */
static int32_t get_swing_angle(seq_context_t *ctx)
{
    if (ctx->swing_angle == NULL) return 0;
    return swing_angle_get_value((const swing_angle_t*)ctx->swing_angle);
}

static int32_t get_vert_angle(seq_context_t *ctx)
{
    if (ctx->lift_angle == NULL) return 0;
    return lift_angle_get_value((const lift_angle_t*)ctx->lift_angle);
}

/* 【G3 / 2026-11-24】举升"条件已满足"判定
 * ------------------------------------------------------------
 * 在 +43°（上限）再发"上升"会被 lift 动作层拒绝，但状态机此时**已经**
 * 先迁到 UP_RUNNING，下一拍 tick 发现到限位 → 进 LIMIT_HOLDING；
 * 紧接着序列发的 SEQ_DOWN 在 LIMIT_HOLDING 里没有跳转行 → 被丢弃，
 * 于是"下降阀从来没开过"，回位的 2 s 保压就成了空动作（m12b 实测）。
 * 修法：条件已满足就干脆不发这条举升指令。 */
static uint8_t lift_step_satisfied(seq_context_t *ctx, const seq_step_t *step)
{
    int32_t v   = get_vert_angle(ctx);
    int32_t tol = (ctx->tolerance > 0) ? ctx->tolerance : 20;

    switch (step->condition) {
    case SEQ_COND_LIFT_GE:   return (v >= step->target) ? 1U : 0U;
    case SEQ_COND_LIFT_LE:   return (v <= step->target) ? 1U : 0U;
    case SEQ_COND_LIFT_NEAR: return (abs(v - step->target) <= tol) ? 1U : 0U;
    default:                 return 0U;
    }
}

/* ============================================================
 * 动作执行
 * ============================================================ */
void seq_action_execute(seq_context_t *ctx, const seq_step_t *step)
{
    SM_ASSERT_PTR(ctx);
    SM_ASSERT_PTR(step);

    switch (step->action) {
        /* ----- 举升动作 ----- */
        case SEQ_ACT_LIFT_UP:
            /* 【G3】已达标就不再发上升，避免 LIMIT_HOLDING 吞掉后续指令 */
            if (lift_step_satisfied(ctx, step) != 0U) {
                rt_kprintf("[Seq] lift already >= %ld, skip up valve\n",
                           (long)step->target);
                break;
            }
            /* 【B3】接管阀门前先撤掉"走到目标角"的监督器，避免它中途把阀关掉 */
            lift_control_move_abort();
            {
                /* 【A4 / 2026-11-25】方向自适应：目标在当前角下方就下降，
                 * 避免 home 在举升 <0° 时仍开下降阀、越走越远直到超时。 */
                int32_t v   = get_vert_angle(ctx);
                int32_t tol = (ctx->tolerance > 0) ? ctx->tolerance : 20;

                if (v > (step->target + tol)) {
                    rt_kprintf("[Seq] lift %ld above target %ld -> descend instead\n",
                               (long)v, (long)step->target);
                    post_event(LIFT_EVT_SEQ_DOWN);
                } else {
                    post_event(LIFT_EVT_SEQ_UP);
                }
            }
            break;

        case SEQ_ACT_LIFT_DOWN:
            if (lift_step_satisfied(ctx, step) != 0U) {
                rt_kprintf("[Seq] lift already meets %ld, skip down valve\n",
                           (long)step->target);
                break;
            }
            lift_control_move_abort();
            {
                /* 【A4】目标在当前角上方就上升（举升 <0° 回零的典型场景） */
                int32_t v   = get_vert_angle(ctx);
                int32_t tol = (ctx->tolerance > 0) ? ctx->tolerance : 20;

                if (v < (step->target - tol)) {
                    rt_kprintf("[Seq] lift %ld below target %ld -> raise instead\n",
                               (long)v, (long)step->target);
                    post_event(LIFT_EVT_SEQ_UP);
                } else {
                    post_event(LIFT_EVT_SEQ_DOWN);
                }
            }
            break;

        case SEQ_ACT_LIFT_HOLD:
            /* 【P7 / B-4】"保持当前输出"不是空动作——前提是上一步声明了
             * keep_lift，引擎才没有在步末关阀。这里只做一件事：把观测打出来，
             * 让人一眼看出"保持的到底是通电还是空等"。
             * 不主动重开阀：若上一步因限位/故障已断电，重开等于绕过保护。 */
            {
                lift_control_t *lift = (lift_control_t*)ctx->vert_ctrl;

                if ((lift != RT_NULL) && (lift->ctx.solenoid_ptr != RT_NULL)) {
                    uint8_t out = lift->ctx.solenoid_ptr->valve_output;

                    rt_kprintf("[Seq] hold: lift valve out=0x%02X %s\n",
                               (unsigned)out,
                               (out != 0U) ? "(still energized)"
                                           : "(NOT energized - hold is empty)");
                }
            }
            break;

        case SEQ_ACT_LIFT_STOP:
            post_event(LIFT_EVT_SEQ_STOP);
            break;

        /* 【B3】举升走到目标角就停：交给 lift_control_move_to 监督
         *（上升 cur>=target、下降 cur<=target+0.5° 关阀，超时/故障中止）。*/
        case SEQ_ACT_LIFT_MOVE_TO:
            {
                int32_t rc;

                /* 【P2 / 2026-11-25】条件已满足就不要再动：
                 * 典型：已在右中位（举升 34°）重按右中，step0 目标 25°，
                 * 若直接 move_to(250) 会把举升先降下去再升回来。 */
                if (lift_step_satisfied(ctx, step) != 0U) {
                    rt_kprintf("[Seq] lift already meets %ld, skip move\n",
                               (long)step->target);
                    break;
                }

                rc = lift_control_move_to(step->target);

                if (rc == 0) {
                    rt_kprintf("[Seq] lift move_to %ld started\n", (long)step->target);
                } else if (rc != -4) {      /* -4 = 已经在目标附近，正常 */
                    rt_kprintf("[Seq] lift move_to %ld refused rc=%ld\n",
                               (long)step->target, (long)rc);
                    ctx->action_refused = 1U;   /* 【A3】下一拍立即中止 */
                }
            }
            break;

        /* ----- 回转动作 ----- */
        case SEQ_ACT_SWING_LEFT:
            post_event(SWING_EVT_SEQ_MOVE_LEFT);
            break;

        case SEQ_ACT_SWING_RIGHT:
            post_event(SWING_EVT_SEQ_MOVE_RIGHT);
            break;

        case SEQ_ACT_SWING_MOVE_TO:
            {
                /* 【H1-B，2026-11-24】一键的回转不再走 swing 状态机
                 *（`SWING_EVT_SEQ_MOVE_*` 在跳转表里没有行，投了也被丢），
                 * 改为直接给轴层**绝对目标**，由位置环自己走到并停住。
                 * 到位判据仍由引擎的 SWING_NEAR（读同一份角度）给出。 */
                int32_t h_current = get_swing_angle(ctx);
                int32_t h_target  = step->target;
                int32_t tol       = (ctx->tolerance > 0) ? ctx->tolerance : 20;
                int32_t diff      = (h_current > h_target)
                                        ? (h_current - h_target)
                                        : (h_target - h_current);

                /* 已在目标位（TC-ONE-003/007/011）：不转，直接让条件成立，
                 * 免得白做一次"解锁→对齐→500ms"的起转流程。 */
                if (diff <= tol) {
                    rt_kprintf("[Seq] swing already at %ld (cur=%ld), skip move\n",
                               (long)h_target, (long)h_current);
                    break;
                }

                /* 【B3 / 2026-11-24】R1 互锁：举升 <25° 不许水平转。
                 * 先把举升抬到 25°，回转目标暂存，由 seq_engine_update 接力发起
                 *（不能在这里死等，否则整个引擎停摆）。 */
                {
                    int32_t v = get_vert_angle(ctx);

                    if (v < (250 - 20)) {
                        (void)lift_control_move_to(250);
                        ctx->swing_deferred        = 1U;
                        ctx->swing_deferred_target = h_target;
                        rt_kprintf("[Seq] swing deferred: lift=%ld <25deg, raise first\n",
                                   (long)v);
                        break;
                    }
                }

                if (swing_axis_reference_valid() == 0U) {
                    rt_kprintf("[Seq] swing move refused: no angle reference (run t_axis zero)\n");
                    ctx->action_refused = 1U;   /* 【A3】 */
                    break;
                }

                if (swing_axis_move_to(h_target) != 0) {
                    rt_kprintf("[Seq] swing move refused (rc!=0), target=%ld\n",
                               (long)h_target);
                    ctx->action_refused = 1U;   /* 【A3】 */
                } else {
                    rt_kprintf("[Seq] swing move_to %ld (from %ld)\n",
                               (long)h_target, (long)h_current);
                }
            }
            break;

        case SEQ_ACT_SWING_STOP:
            post_event(SWING_EVT_SEQ_STOP);
            break;

        /* ----- 通用动作 ----- */
        case SEQ_ACT_DELAY:
            /* 纯延时，不做动作 */
            break;

        case SEQ_ACT_CUSTOM:
            if (step->custom_action) {
                step->custom_action(ctx);
            }
            break;

        default:
            break;
    }

    /* 【B3 / 2026-11-24】并行从动动作：进入步骤时触发**一次**，不参与完成条件。
     * 典型：回转移动的同时把举升推到 34°（展开）、或边转边降到 25°（回位）。
     * 目标由 lift_control 的监督器负责停住，不会一直顶到限位。 */
    if (step->aux_action == SEQ_ACT_LIFT_MOVE_TO) {
        int32_t rc = lift_control_move_to(step->aux_target);

        if ((rc == 0) || (rc == -4)) {
            rt_kprintf("[Seq] aux lift -> %ld (rc=%ld)\n",
                       (long)step->aux_target, (long)rc);
        } else {
            rt_kprintf("[Seq] aux lift -> %ld refused rc=%ld\n",
                       (long)step->aux_target, (long)rc);
            ctx->action_refused = 1U;       /* 【A3】 */
        }
    }
}

/* ============================================================
 * 停止当前步骤的所有输出
 * ------------------------------------------------------------
 * 【P7 / B-4】stop_lift=0 时保留举升阀输出，供下一步"保持 N 秒"继续吃。
 * 回转始终停止：序列里没有任何一步需要跨步保持回转。
 * ============================================================ */
void seq_action_stop_ex(seq_context_t *ctx, uint8_t stop_lift)
{
    SM_ASSERT_PTR(ctx);

    /* 停止回转：【H1-B】一键的回转由 swing_axis 直接驱动，状态机停在 IDLE，
     * 所以 `SWING_EVT_SEQ_STOP` 没有跳转行、投了也没人接。这里直接调轴层：
     *   位置环减速 → in_pos → FOC IDLE → 锁抱闸（轴自己完成）。
     * 手动路径的停止仍由 `swing_act_enter_locking` 调同一个函数。
     *
     * 【B1】但"手动打断一键"这一种中止不能停回转：那条路要交给
     * swing_axis 的 manual takeover（停稳后重新对齐再 jog），
     * 一旦在这里 stop，会清掉接管标志并锁闸，等于把接管取消。 */
    /* 【P1 / 2026-11-25】一键 A→B 抢占时不停止回转：
     * B 的 SWING_MOVE_TO 会直接重定向；停在这里会重新引入
     * "先停在按键点、B 的 move_to 被 -3 拒绝"的老问题。 */
    if ((ctx->keep_swing_target == 0U) &&
        (g_swing_obj.ctx.left_sw_pressed == 0U) &&
        (g_swing_obj.ctx.right_sw_pressed == 0U)) {
        swing_axis_stop();
    }

    /* 停止举升（按调用方要求）
     * 【PRI-005 / 2026-11-24】手动升降键按住时不要把举升阀关掉：
     * 这条中止就是"操作员按了上升/下降"引起的，关闭会把他刚下的手动命令
     * 抵消掉（TC-PRI-005 要求"一键中断；下降按手动执行"）。
     * 回转侧的同类处理见上面 B1 的判断。 */
    if ((stop_lift != 0U) &&
        (g_lift_obj.ctx.up_sw_pressed == 0U) &&
        (g_lift_obj.ctx.down_sw_pressed == 0U)) {
        /* 【B3】若有"走到目标角"的监督器在跑，先让它收口（它会发一次 STOP），
         * 避免出现"目标还在、阀被另一条 STOP 关掉"的半状态。 */
        if (lift_control_move_active() != 0U) {
            lift_control_move_abort();
        } else {
            post_event(LIFT_EVT_SEQ_STOP);
        }
    }
}

void seq_action_stop(seq_context_t *ctx)
{
    seq_action_stop_ex(ctx, 1U);
}
