/**
 * @file    swing_actions.c
 * @brief   回转控制动作函数实现
 *
 * @note  2026-11-15 C3 批（Q-C3 按建议代裁定 / 设计基线 §4.2 E-2）：
 *        原 7 处直接 StateMachine_SendEvent(&g_swing_obj.sm_instance, ...)
 *        绕过聚合根，现全部改走**专用投递接口**
 *        control_object_process(&g_swing_obj.base, event)。
 *        语义不变：仍是「上游条件匹配后投一次」，引擎不因此变成周期调度（E-1）。
 *        基类会先校验 base.sm 非空与 is_initialized，再同步触发查表迁移。
 *
 *        保留 StateMachine_GetState(&g_swing_obj.sm_instance) 只读查询
 *        （发生在 swing_act_tick_check 的分状态判定里），它不改变状态，
 *        不属 E-2「禁止直调 SendEvent / SetState」范围，登记为后续可选收口点。
 */

#include "swing_actions.h"

/* 【2026-11-10 彩标 P0】
 * 回转动作分级：
 *   模式禁止 / 限位拦截 / 需重按    -> WARN（操作被拒绝，但无危险）
 *   刹车请求失败 / 刹车 FAULT      -> ERR （功能失效，需排查）
 *   进入 FAULT 态                  -> FAULT（安全事件，红底）
 *   解锁/锁定推进过程              -> INFO（正常流程）*/
#include "../log/log_color.h"
#include "swing_control.h"
#include "swing_angle.h"
#include "swing_axis.h"
#include "../protect/protect_bits.h"
#include "../mode/sys_mode.h"
#include "framework/state_engine/sm_assert.h"
#include "app_event.h"
#include "../hw/hw_brake.h"
#include "../bsp/bsp_brake.h"
#include "../motor/foc/encoder_calib.h"   /* g_motor_is_aligned */
#include "../service/input_sim.h"          /* g_bench_nolimit：DYNO 关闭全部软限位 */
#include <rtthread.h>

/* ============================================================
 * 外部引用：刹车盘对象（在 app_hw.c 中定义）
 * ============================================================ */
extern hw_brake_t g_swing_brake;

/* H1-A：电机输出统一走 swing_axis；原 motor_start 是空操作（ops=NULL）。 */

/* 前置声明：进入动作被拒时统一走"松手"收尾（定义见下方） */
static void swing_abort_running(swing_context_t *hctx, app_event_t up_event);

/* ============================================================
 * Enter 回调
 * ============================================================ */
void swing_act_enter_idle(StateContext_t ctx)
{
    swing_context_t *hctx = (swing_context_t*)ctx;

    SM_ASSERT_PTR(hctx);

    /* H1-A：停止轴（位置环走完最后增量后由 axis 锁抱闸） */
    swing_axis_stop();

    hctx->from_sequence = 0;

    /* 【2026-12-03】回到 IDLE（一次动作已彻底结束）时清掉方向记忆：
     * pending_dir 原先是"只置不清"，任何一次漏判的上升沿都会让方向
     * 永久停在旧值，导致后续"按反方向却仍朝原方向跑"。
     * 放在 enter_idle 而不是松开瞬间，是为了让松开时的
     * LEFT_UP / RIGHT_UP 上报仍能读到正确的 pending_dir。 */
    {
        uint8_t req = hctx->rev_req;

        hctx->pending_dir = 0U;
        hctx->cur_dir     = 0U;
        hctx->rev_req     = 0U;
        hctx->stop_dir    = 0U;

        /* 【2026-12-03】停车期间挂起的反方向请求：此刻已停稳、抱闸已锁，
         * 且按键仍按着（cur_dir 已在上面取出）→ 自动重投 DOWN 事件，
         * 等价于操作员"松开、等停稳、再按一次"，但不需要真的松手。
         * 用同步投递（本文件已有先例），避免 post_event 的排队延迟。 */
        if (req != 0U) {
            uint8_t held = hctx->rev_held;

            /* 【2026-12-05】反向短按 = 就地停，不补一步。
             * 停车期间按反方向且已松开，只用于确认"停在这里"，
             * 不能再反向走 1°；同方向短按才继续补一步。
             * 双按场景已由 double_press 保护，不会走到这里补短步。 */
            if ((held == 0U) && (req != hctx->stop_dir)) {
                LOG_INFO("[Swing] opposite short: dir=%u stop_dir=%u -> stop only\n",
                         (unsigned)req, (unsigned)hctx->stop_dir);
                req = 0U;
            }
        }

        if (req != 0U) {
            uint8_t held = hctx->rev_held;

            /* 关键：重投事件会走到 enter_unlocking，那里按
             * cur_dir(优先) / pending_dir(回落) 取方向，
             * 所以先把方向塞回去，否则方向为 0 → 解锁后无法起步。 */
            hctx->pending_dir = req;
            hctx->cur_dir     = req;

            /* 短按：等轴真正进 POSITION 后再补一个 UP，让它只走一步。
             * 不能在投递 DOWN 之后立刻补 UP —— 那时还在 WAIT_BRAKE/ALIGN，
             * swing_axis_stop() 会直接中止解锁，一步都不会走。 */
            hctx->rev_step = (held == 0U) ? 1U : 0U;

            LOG_INFO("[Swing] pending resume: dir=%u %s\n",
                     (unsigned)req, (held != 0U) ? "(held: continuous)" : "(short: one step)");

            (void)control_object_process(&g_swing_obj.base,
                                         (req == SWING_AXIS_DIR_RIGHT)
                                             ? SWING_EVT_RIGHT_DOWN
                                             : SWING_EVT_LEFT_DOWN);
        }
    }
}

/* ============================================================
 * Enter 回调：解锁中
 * ============================================================ */
void swing_act_enter_unlocking(StateContext_t ctx)
{
    swing_context_t *hctx = (swing_context_t*)ctx;

    SM_ASSERT_PTR(hctx);

    /* 模式检查 */
    if (!sys_mode_allows_swing_motion()) {
        LOG_WARN("[Swing] Motion not allowed by mode\n");
        control_object_process(&g_swing_obj.base,
                               SWING_EVT_BRAKE_FAULT);
        return;
    }

    /* 【2026-11-24 需求变更】编码器故障时禁止一切回转动（含手动）。
     * 旧口径 Q30-a（2026-11-10）"报故障但不影响手动"已作废。
     * 放在解锁之前：不解锁就不会出现"闸着硬转"，也不给 axis 起转机会。
     * 这一道覆盖"只置标志、不进 FAULT"的注入路径（t_encfault）。 */
    if (hctx->encoder_fault != 0U) {
        LOG_WARN("[Swing] Encoder fault: motion refused\n");
        swing_abort_running(hctx, (hctx->pending_dir == 2U) ? SWING_EVT_RIGHT_UP
                                                            : SWING_EVT_LEFT_UP);
        return;
    }

    /* 【2026-12-02】电角度未校准（g_motor_is_aligned==0）时禁止进入单步。
     * 否则 SM 会推进到 UNLOCKING/RUNNING，而轴层在 axis_enter_position()
     * 直接拒绝 —— 结果机器卡在非 IDLE 状态：既不动作，又让"标定零位"
     * 因 swing 非 IDLE 被拒，只能重启。放在解锁之前，连闸都不解。 */
    if (g_motor_is_aligned == 0U) {
        LOG_WARN("[Swing] Electrical angle NOT calibrated: jog refused (run focmode 3)\n");
        swing_abort_running(hctx, (hctx->pending_dir == 2U) ? SWING_EVT_RIGHT_UP
                                                            : SWING_EVT_LEFT_UP);
        return;
    }

    /* 请求解锁 */
    if (hw_brake_unlock(&g_swing_brake) != RT_EOK) {
        LOG_ERR("[Swing] brake unlock request failed\n");
        control_object_process(&g_swing_obj.base,
                               SWING_EVT_BRAKE_FAULT);
        return;
    }

    /* H1-A：记录按键时刻（起动计时起点）和方向
     *
     * 【2026-12-03】方向优先取 cur_dir（本帧真实按住的键），
     * 只有 cur_dir 为 0（上升沿已松开）时才回落到 pending_dir。
     * 这样"按右却跑左"不会再发生——pending_dir 是上升沿量且从不清零，
     * 一旦被互斥过滤吞掉就会永久停在旧方向。 */
    {
        uint8_t dir_use = (hctx->cur_dir != 0U) ? hctx->cur_dir : hctx->pending_dir;

        if (dir_use == 1U) {
            swing_axis_prepare(SWING_AXIS_DIR_LEFT);
        } else if (dir_use == 2U) {
            swing_axis_prepare(SWING_AXIS_DIR_RIGHT);
        }

        LOG_INFO("[Swing] Unlocking (dir=%d, cur=%d)...\n",
                 dir_use, hctx->cur_dir);
    }
}

/* ============================================================
 * Enter 回调：锁止中
 * ============================================================ */
void swing_act_enter_locking(StateContext_t ctx)
{
    swing_context_t *hctx = (swing_context_t*)ctx;

    SM_ASSERT_PTR(hctx);

    /* H1-A：axis 负责停止 + 等 in_pos 后再锁抱闸 */
    swing_axis_stop();

    /* 【2026-12-03】记录"本次停车开始时电机在往哪转"。
     * 必须用轴层的 dir（只在 prepare 时改写，此刻仍是旧值），
     * 不能用 pending_dir —— 反方向的上升沿已经把它改写了。 */
    hctx->stop_dir = swing_axis_get_dir();
    hctx->rev_req  = 0U;
    hctx->rev_held = 0U;
    hctx->rev_step = 0U;

    LOG_INFO("[Swing] Locking... (lsw=%u rsw=%u dir=%u stop=%u)\n",
             (unsigned)hctx->left_sw_pressed,
             (unsigned)hctx->right_sw_pressed,
             (unsigned)hctx->pending_dir, (unsigned)hctx->stop_dir);
}

/* ============================================================
 * 【P8 / D-1】运行态进入动作被拒绝后的收尾
 * ------------------------------------------------------------
 * 跳转表是"先迁移状态、再执行 enter"（state_engine.c:124-129），
 * 所以 enter 里直接 return 会留下"状态在 RUNNING、电机没转"的假象：
 *   - t_swing 误报 LEFT_RUNNING；
 *   - 状态帧接了真实值后，HMI 会误报"电机在转"。
 *
 * 正确收尾是走一次"松手"：RUNNING → LOCKING → IDLE。
 * 这样刹车也会被重新锁上（拦截时刹车是解锁状态），与正常松手一致。
 *
 * 用同步投递而非 post_event：工程里 enter_brake_check 已有同款用法
 * （投 BRAKE_FAULT 进 FAULT），state_engine 先改 cur_state 再调 enter，
 * 重入时内层迁移不会被外层覆盖。
 * ============================================================ */
static void swing_abort_running(swing_context_t *hctx, app_event_t up_event)
{
    SM_ASSERT_PTR(hctx);
    (void)control_object_process(&g_swing_obj.base, up_event);
}

void swing_act_enter_left_running(StateContext_t ctx)
{
    swing_context_t *hctx = (swing_context_t*)ctx;

    SM_ASSERT_PTR(hctx);

//    if (hw_brake_get_state(&g_swing_brake) != BRAKE_STATE_UNLOCKED) {
//        rt_kprintf("[Swing] Motion not allowed by mode\n");
//        return;
//    }

    /* 模式检查 */
    if (!sys_mode_allows_swing_motion()) {
        LOG_WARN("[Swing] Motion not allowed by mode\n");
        swing_abort_running(hctx, SWING_EVT_LEFT_UP);
        return;
    }

    /* 超限拦截 */
    if (hctx->forbidden_dirs & SWING_FORBID_LEFT) {
        LOG_WARN("[Swing] Left motion forbidden (limit)\n");
        swing_abort_running(hctx, SWING_EVT_LEFT_UP);
        return;
    }

    /* 【2026-12-03】方向一致性断言：状态机说"左"，轴层必须也准备的是"左"。 */
    if (swing_axis_get_dir() != SWING_AXIS_DIR_LEFT) {
        LOG_ERR("[Swing] DIR MISMATCH: state=LEFT axis_dir=%u -> abort\n",
                (unsigned)swing_axis_get_dir());
        swing_abort_running(hctx, SWING_EVT_LEFT_UP);
        return;
    }

    /* 启动电机左转 */
    if (swing_axis_start() == 0U) {
        swing_abort_running(hctx, SWING_EVT_LEFT_UP);
        return;
    }
}

void swing_act_enter_right_running(StateContext_t ctx)
{
    swing_context_t *hctx = (swing_context_t*)ctx;

    SM_ASSERT_PTR(hctx);

    /* 模式检查 */
    if (!sys_mode_allows_swing_motion()) {
        LOG_WARN("[Swing] Motion not allowed by mode\n");
        swing_abort_running(hctx, SWING_EVT_RIGHT_UP);
        return;
    }

    /* 超限拦截 */
    if (hctx->forbidden_dirs & SWING_FORBID_RIGHT) {
        LOG_WARN("[Swing] Right motion forbidden (limit)\n");
        swing_abort_running(hctx, SWING_EVT_RIGHT_UP);
        return;
    }

    /* 【2026-12-03】方向一致性断言：状态机说"右"，轴层必须也准备的是"右"。
     * 不一致说明 prepare() 与状态迁移之间被插了别的方向，
     * 此时启动 = 带着错误方向、错误限位跑，必须拦下。 */
    if (swing_axis_get_dir() != SWING_AXIS_DIR_RIGHT) {
        LOG_ERR("[Swing] DIR MISMATCH: state=RIGHT axis_dir=%u -> abort\n",
                (unsigned)swing_axis_get_dir());
        swing_abort_running(hctx, SWING_EVT_RIGHT_UP);
        return;
    }

    /* 启动电机右转 */
    if (swing_axis_start() == 0U) {
        swing_abort_running(hctx, SWING_EVT_RIGHT_UP);
        return;
    }
}

void swing_act_enter_fault(StateContext_t ctx)
{
    swing_context_t *hctx = (swing_context_t*)ctx;

    SM_ASSERT_PTR(hctx);

    /* 立即停止电机 + 锁抱闸 */
    swing_axis_abort();

    LOG_FAULT("[Swing] Enter FAULT state\n");
}

/* ============================================================
 * Exit 回调
 * ============================================================ */
void swing_act_exit_left_running(StateContext_t ctx)
{
    (void)ctx;
    swing_axis_stop();
}

void swing_act_exit_right_running(StateContext_t ctx)
{
    (void)ctx;
    swing_axis_stop();
}

/* ============================================================
 * 50ms Tick 检查
 * ============================================================ */
void swing_act_tick_check(StateContext_t ctx)
{
    swing_context_t *hctx = (swing_context_t*)ctx;
    swing_angle_t   *angle;
    swing_state_t    cur_state;

    SM_ASSERT_PTR(hctx);
    SM_ASSERT_PTR(hctx->angle_ptr);

    angle = hctx->angle_ptr;

    /* H1-A：轴状态机每 50ms 推进（抱闸 / 位置环目标 / 停止锁闸） */
    swing_axis_tick();

      /* 【2026-12-03】短按重放收尾：挂起的短按已重投 DOWN，轴真正进入
       * POSITION（已解锁、已对齐、开始走）后立刻补一个 UP，
       * 变成一个"最小步"，与手动短按的手感一致。 */
      if ((hctx->rev_step != 0U) &&
          (swing_axis_get_state() == SWING_AXIS_POSITION)) {
          uint8_t d = hctx->rev_req;

          hctx->rev_step = 0U;
          LOG_INFO("[Swing] pending resume: short step done, send UP\n");
          (void)control_object_process(&g_swing_obj.base,
                                       (d == SWING_AXIS_DIR_RIGHT)
                                           ? SWING_EVT_RIGHT_UP
                                           : SWING_EVT_LEFT_UP);
      }

    /* ----- 全局：更新超限拦截掩码 ----- */
    hctx->forbidden_dirs = 0;
    /* 【2026-12-04】DYNO 要求连续转：swing_axis / swing_events 两层限位已关，
     * 这一层（swing_angle 标志 → enter_*_running 拦截）也必须关；
     * 否则越过 +216°/−101° 后，松手再按同方向会被 "limit" 拒绝。 */
    if (g_bench_nolimit == 0U) {
        if (swing_angle_is_left_limit(angle)) {
            hctx->forbidden_dirs |= SWING_FORBID_LEFT;
        }
        if (swing_angle_is_right_limit(angle)) {
            hctx->forbidden_dirs |= SWING_FORBID_RIGHT;
        }
    }

    /* ----- 分状态 Tick 处理 ----- */
    cur_state = (swing_state_t)StateMachine_GetState(&g_swing_obj.sm_instance);

    /* 【2026-11-24 需求变更】故障在运动中发生 → 立即收尾。
     * 覆盖"只置标志、不驱动状态机"的注入路径（t_encfault）；
     * 真实解算失效那条会同时投 ENCODER_FAULT 事件，进 FAULT 态。
     * 收尾走"松手"：RUNNING/UNLOCKING → LOCKING → IDLE，刹车随之锁上。 */
    if ((hctx->encoder_fault != 0U) &&
        ((cur_state == H_STATE_UNLOCKING) ||
         (cur_state == H_STATE_LEFT_RUNNING) ||
         (cur_state == H_STATE_RIGHT_RUNNING))) {
        LOG_WARN("[Swing] Encoder fault: abort motion\n");
        control_object_process(&g_swing_obj.base,
                               (cur_state == H_STATE_RIGHT_RUNNING)
                                   ? SWING_EVT_RIGHT_UP
                                   : SWING_EVT_LEFT_UP);
        cur_state = (swing_state_t)StateMachine_GetState(&g_swing_obj.sm_instance);
    }

    switch (cur_state) {
    case H_STATE_UNLOCKING: {
        hw_brake_state_t st = hw_brake_get_state(&g_swing_brake);
        if (st == BRAKE_STATE_UNLOCKED) {
            /* 【2026-12-03】原来 if(==1) else → pending_dir 为 0（无方向）
             * 会被当成"右转"，是实打实的误判。改为显式三分支：
             * 无方向时不启动，退回 LOCKING 停车。 */
            if (hctx->pending_dir == SWING_AXIS_DIR_LEFT) {
                control_object_process(&g_swing_obj.base,
                                       SWING_EVT_BRAKE_UNLOCKED_LEFT);
            } else if (hctx->pending_dir == SWING_AXIS_DIR_RIGHT) {
                control_object_process(&g_swing_obj.base,
                                       SWING_EVT_BRAKE_UNLOCKED_RIGHT);
            } else {
                LOG_ERR("[Swing] brake unlocked but no direction (pending=0): abort\n");
                control_object_process(&g_swing_obj.base, SWING_EVT_LEFT_UP);
            }
        } else if (st == BRAKE_STATE_FAULT) {
            LOG_ERR("[Swing] brake FAULT during unlock\n");
            (void)Protect_SetBit(PRT_F_BRAKE_FAULT);
            control_object_process(&g_swing_obj.base,
                                   SWING_EVT_BRAKE_FAULT);
        }
        break;
    }

    case H_STATE_LOCKING: {
        hw_brake_state_t st = hw_brake_get_state(&g_swing_brake);

        /* 【2026-12-03】必须在这里调用：swing_act_tick_locking() 原先
         * **没有任何调用者**（本 switch 自己内联做了制动判断），
         * 换向挂起的检测就写在那个函数里，不调用的活它永远不执行。 */
        swing_act_tick_locking(ctx);

        if (st == BRAKE_STATE_LOCKED) {
            control_object_process(&g_swing_obj.base,
                                   SWING_EVT_BRAKE_LOCKED);
        } else if (st == BRAKE_STATE_FAULT) {
            LOG_ERR("[Swing] brake FAULT during lock\n");
            (void)Protect_SetBit(PRT_F_BRAKE_FAULT);
            control_object_process(&g_swing_obj.base,
                                   SWING_EVT_BRAKE_FAULT);
        }
        break;
    }

    default:
        break;
    }
}

/* ============================================================
 * Tick 检查：解锁中
 * ============================================================ */
void swing_act_tick_unlocking(StateContext_t ctx)
{
    swing_context_t *hctx = (swing_context_t*)ctx;
    (void)hctx;

    hw_brake_state_t st = hw_brake_get_state(&g_swing_brake);

    if (st == BRAKE_STATE_UNLOCKED) {
        /* 状态机切到 left_running 或 right_running */
    } else if (st == BRAKE_STATE_FAULT) {
        LOG_ERR("[Swing] brake FAULT during unlock\n");
        /* 状态机切到 fault */
    }
}


/* ============================================================
 * Tick 检查：锁止中
 * ============================================================ */
void swing_act_tick_locking(StateContext_t ctx)
{
    swing_context_t *hctx = (swing_context_t*)ctx;

    hw_brake_state_t st = hw_brake_get_state(&g_swing_brake);

    /* 【2026-12-03】停车/锁闸期间（电机仍在减速）收到反方向按键：
     * LOCKING 态没有 DOWN 跳转项，事件会被状态机直接丢弃；
     * 而按键一直按着不会再有上升沿 → 操作员必须松手重按。
     * 这里把"与本次停车方向相反且当前仍按住"记进 rev_req，
     * 等回到 IDLE 时自动重新起步（见 swing_act_enter_idle）。 */
    /* 【2026-12-03】停车/锁闸窗口内收到**任意方向**的按键都要接住，共四种情况：
     *   ① 长按反方向 → rev_dir=反向, rev_held=1 → 停稳后反向持续跑
     *   ② 长按同方向 → rev_dir=同向, rev_held=1 → 停稳后同向继续跑
     *   ③ 短按反方向 → rev_dir=反向, rev_held=0 → 只停车，不再反向补步
     *   ④ 短按同方向 → rev_dir=同向, rev_held=0 → 停稳后同向走一步
     * 双按场景由 double_press 保护：松手不补短步，剩余键按住才长按重放。
     * 注意"同方向"也要接：操作员长按不松，说明它想继续走，不该停在原地。 */
    if (hctx->double_press != 0U) {
        /* 【2026-12-05】双按停车保护：
         * 双按后松手不能再补"短按一步"，否则一次停车会多走一步。
         * 只有停稳时剩余键仍按住，才按长按重放；要短步必须两键全松后重按。 */
        if (hctx->cur_dir != 0U) {
            if (hctx->rev_req != hctx->cur_dir) {
                hctx->rev_req = hctx->cur_dir;
                LOG_INFO("[Swing] double-press resume: dir=%u (held: continuous)\n",
                         (unsigned)hctx->rev_req);
            }
            hctx->rev_held = 1U;
        } else {
            hctx->rev_req  = 0U;
            hctx->rev_held = 0U;
        }
    } else if (hctx->cur_dir != 0U) {
        if (hctx->rev_req != hctx->cur_dir) {
            hctx->rev_req = hctx->cur_dir;
            LOG_INFO("[Swing] pending press: dir=%u (stop_dir=%u, during locking)\n",
                     (unsigned)hctx->rev_req, (unsigned)hctx->stop_dir);
        }
        hctx->rev_held = 1U;          /* 仍按着 */
    } else if (hctx->rev_req != 0U) {
        if (hctx->rev_held != 0U) {
            hctx->rev_held = 0U;      /* 挂起期间松开了 → 按短按处理 */
            LOG_INFO("[Swing] pending press released: dir=%u -> short (one step)\n",
                     (unsigned)hctx->rev_req);
        }
    }

    if (st == BRAKE_STATE_LOCKED || st == BRAKE_STATE_FAULT) {
        /* 状态机切到 idle */
    }
}
