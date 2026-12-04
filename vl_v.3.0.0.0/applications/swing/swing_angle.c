/**
 * @file    swing_angle.c
 * @brief   回转角度对象实现
 */

#include "swing_angle.h"

/* ============================================================
 * 【2026-12-02 重构】解算无效是否报 encoder_fault
 * ------------------------------------------------------------
 * 新架构：绝对位置只在上电冷启动时全扫一次，运行期用 ABZ 增量跟踪。
 * 因此"某次解算失败"不再等于"编码器坏"，不应把整机锁进 FAULT。
 * 真正需要报故障的只剩：ABZ 无脉冲 / SPI 读不到。
 * 置 1 可恢复旧行为（一次解算失败就锁机）。
 * ============================================================ */
#ifndef SWING_SOLVE_FAULT_ENABLE
#define SWING_SOLVE_FAULT_ENABLE   0
#endif

/* 【2026-11-10 彩标 P0】角度解算失效=FAULT（安全事件，红底）*/
#include "../log/log_color.h"
#include "framework/state_engine/sm_assert.h"
#include <stddef.h>
#include <rtthread.h>
#include "../angle/abs_angle.h"
#include "app_event.h"
#include "../config/sys_config.h"   /* P6：swing_zero_stop */
#include "../config/protect_cfg.h" /* PRT_* 保护参数统一入口 */
#include "../service/input_sim.h"   /* 台架模拟（任务清单 §11） */

/* ============================================================
 * 全局对象
 * ============================================================ */
swing_angle_t g_swing_angle;

/* ============================================================
 * 解算有效性判定（2026-11-10 新增，REQ-017.1 前提）
 * ------------------------------------------------------------
 * 为什么需要它：
 *   过零停车/限位判定的前提是"角度数字可信"。
 *   若三编码器解算失败（NO_MATCH / AMBIGUOUS / JUMP），
 *   current_angle_x10 可能是任意值，此时判定"过零"会误触发。
 *
 * 判据：mode ∈ {COARSE, INCR} 且 last_err == OK
 *   - UNINIT：上电解算未完成 → 不可信
 *   - LOST  ：增量丢失需重解算 → 不可信
 *   - COARSE：已解算但未切增量，精度够用于限位/零位判断 → 可信
 *
 * ⚠ 本函数不改角度值，只回答"可不可信"。
 *   解算失败时上层应报编码器故障，而不是拿角度去判断位置。
 * ============================================================ */
uint8_t swing_angle_is_solve_valid(void)
{
    abs_angle_state_t st;

#if (INPUT_SIM_ENABLE && SWING_ANGLE_SIM_ENABLE)
    /* 台架模拟：t_sim swing <x10> 打开时让 is_solve_valid() 返回 1，
     * 避免 position 恒为 UNKNOWN。 */
    if (input_sim_active(INPUT_SIM_SWING) != 0U) {
        return 1U;
    }
#endif

    abs_angle_get_state(&st);

    if (st.last_err != ABS_ANGLE_OK) {
        return 0U;
    }
    if ((st.mode != ABS_ANGLE_MODE_COARSE) &&
        (st.mode != ABS_ANGLE_MODE_INCR)) {
        return 0U;
    }
    return 1U;
}

/* ============================================================
 * 过零检测 —— 2026-12-01 已移除（改由轴层统一处理）
 * ------------------------------------------------------------
 * 原实现 swing_crossed_zero()：用符号翻转判断"实际跨过 0°"，
 * 检出后投 SWING_EVT_ZERO_REACHED，状态机据此进 LOCKING。
 *
 * 移除原因（实测日志）：
 *   ① 与轴层 axis_zero_stop_guard() 是两套独立机制，不看 zero_armed，
 *      只要跨过 0 就投事件；
 *   ② 投事件时**不改位置环目标**，SM 进 LOCKING 后轴仍去追原来的
 *      cur±lead，于是"过零后又自己跑了约 18°"才停（实测 −18.7°）；
 *   ③ 按键还按着时 SM 就跳 LOCKING（[Swing] Locking (lsw=1)），操作员无法预期。
 *
 * 轴层会提前一个刹车距离（lead）把目标钳到 0 并置 stop_req，动作更早更准，
 * 且带"每次按压只截一次"的 zero_armed 保护。
 * 跳转表里两条 ZERO_REACHED 行保留（已无生产者，不会触发）。
 * ============================================================ */

/* ============================================================
 * 内部辅助：编码器值 → 角度（0.1°精度）
 * @note 假设编码器已转换为角度值（0.1°精度）
 *       实际项目中此函数可能需要根据编码器分辨率进行换算
 * ============================================================ */
static int32_t calc_angle_from_encoder(int32_t encoder_raw, int32_t zero_offset)
{
    return encoder_raw - zero_offset;
}

/* ============================================================
 * 内部辅助：判断位置
 * ============================================================ */
static swing_position_t determine_position(swing_angle_t *angle)
{
    int32_t a = angle->current_angle_x10;

    /* 零位判定（优先级最高） */
    if (a >= (angle->zero_center_x10 - angle->zero_tolerance_x10) &&
        a <= (angle->zero_center_x10 + angle->zero_tolerance_x10)) {
        return SWING_POS_ZERO;
    }

    /* 左限位判定 */
    if (a <= (angle->left_limit_x10 + angle->limit_tolerance_x10)) {
        return SWING_POS_LEFT_LIMIT;
    }

    /* 右限位判定 */
    if (a >= (angle->right_limit_x10 - angle->limit_tolerance_x10)) {
        return SWING_POS_RIGHT_LIMIT;
    }

    /* 其他为中间位 */
    return SWING_POS_MIDDLE;
}

/* ============================================================
 * 内部辅助：更新位置标志
 * ============================================================ */
static void update_position_flags(swing_angle_t *angle)
{
    angle->is_at_left_limit = (angle->position == SWING_POS_LEFT_LIMIT);
    angle->is_at_right_limit = (angle->position == SWING_POS_RIGHT_LIMIT);
    angle->is_at_zero = (angle->position == SWING_POS_ZERO);
    angle->is_at_middle = (angle->position == SWING_POS_MIDDLE);
}

/* ============================================================
 * 内部辅助：位置变化处理
 * ============================================================ */
static void handle_position_change(swing_angle_t *angle)
{
    if (angle->last_position == angle->position) {
        return;
    }

    if (angle->on_position_change != NULL) {
        angle->on_position_change(angle->last_position, angle->position);
    }

    angle->last_position = angle->position;
}

/* ============================================================
 * 公开 API
 * ============================================================ */

void swing_angle_init(swing_angle_t *angle,
                     int32_t encoder_zero_offset,
                     swing_encoder_getter_t getter,
                     void *user_data)
{
    SM_ASSERT_PTR(angle);

    /* 限位常量（符合 REQ001-FUN001）
     *
     * 【2026-11-10 调整：极限电子限位在 ±2° 物理容差外再扩 1°】
     *
     * 为什么需要扩这 1°：
     *   控制目标 2150 与限位 2150 完全重合，而两边容差都是 ±2°：
     *     序列完成点 = target - seq_tol  = 2150 - 20 = 2130
     *     限位触发点 = limit  - lim_tol  = 2150 - 20 = 2130
     *   两者数值完全相同 ⇒ 依赖 50ms tick 内事件处理先后，
     *   一旦 seq_tol 收紧到 10(±1°) 就变成"限位先停、序列永不完成"。
     *
     * 现在的分工（用户 2026-11-10 裁定）：
     *   控制目标误差  = ±2.0°  （序列/定位的验收口径，不变）
     *   极限电子限位  = 物理极限外再放 1.0°
     *
     * 扩 1° 后：
     *   限位触发点 = 2160 - 20 = 2140
     *   序列完成点 = 2150 - 20 = 2130
     *   ⇒ 序列先完成，余量 1.0°，不再依赖事件顺序
     *
     * ⚠ 左侧同理：-1000 → -1010，限位触发点 -1010 + 20 = -990；
     *   若序列到 -1000，完成点 -1000 + 20 = -980 > -990，序列先完成 ✓
     *
     * ⚠ 这 1° 是**软件电子限位**的放宽，不是机械行程的放宽。
     *   机械行程（mech_cfg 的 MECH_DEF_OUT_MIN/MAX_X10）保持不变，
     *   它约束的是角度解算的合法域，与限位触发是两件事。
     */
    angle->left_limit_x10 = PRT_SWING_LIMIT_L_X10;       /* -101.0° */
    angle->right_limit_x10 = PRT_SWING_LIMIT_R_X10;      /* +216.0° */
    angle->zero_center_x10 = 0;          /* 0.0° */
    angle->limit_tolerance_x10 = PRT_SWING_LIMIT_TOL_X10; /* ±2° */
    angle->zero_tolerance_x10 = 5;       /* ±0.5° */

    /* 物理量 */
    angle->encoder_zero_offset = encoder_zero_offset;
    angle->current_angle_x10 = 0;

    /* 位置状态 */
    angle->position = SWING_POS_UNKNOWN;
    angle->last_position = SWING_POS_UNKNOWN;
    angle->is_at_left_limit = 0;
    angle->is_at_right_limit = 0;
    angle->is_at_zero = 0;
    angle->is_at_middle = 0;

    /* 依赖注入 */
    angle->get_encoder = getter;
    angle->user_data = user_data;
    angle->on_position_change = NULL;
    angle->on_fault_change = NULL;
    angle->enc_fault_reported = 0;
    angle->enc_fault_src_mask = 0U;

    angle->is_initialized = 1;
}

void swing_angle_bind_sensor(swing_angle_t *angle,
                            swing_encoder_getter_t getter,
                            void *user_data)
{
    SM_ASSERT_PTR(angle);
    SM_ASSERT_MSG(angle->is_initialized, "Swing angle not initialized");

    angle->get_encoder = getter;
    angle->user_data = user_data;
}

/* 【2026-12-02】解算失败去抖计数（连续 3 次才报 encoder_fault）
 * s_solve_reported：一次"失败串"里只报一次，避免每 50ms 刷屏 */
static uint8_t s_solve_fail_cnt  = 0U;
static uint8_t s_solve_reported  = 0U;

void swing_angle_update(swing_angle_t *angle)
{
    int32_t  encoder_raw;
    uint8_t  solve_ok;

    SM_ASSERT_PTR(angle);
    SM_ASSERT_MSG(angle->is_initialized, "Swing angle not initialized");
    SM_ASSERT_PTR(angle->get_encoder);

    /* ---- 1. 先判解算有效性（2026-11-10 Q30-a）----
     *
     * 【先判的边界（2026-12-01 修正）】
     *   先判只决定 position / flags / encoder_fault；
     *   角度无论如何都会用 raw 更新，所以这里不再有"避免暴露错误角度"的作用。
     *
     * 【解算失败的动作】
     *   ① 置 position = UNKNOWN（让上层知道不可信）；
     *   ② 置 enc_fault_reported 并经 on_fault_change 写 ctx.encoder_fault
     *      （2026-11-23 补齐：此前只有事件、没人写标志，导致显示与门禁失效）；
     *   ③ 投 SWING_EVT_ENCODER_FAULT（状态机进 FAULT、停电机）。
     *   编码器故障**禁止一切回转（含手动）**（2026-11-24 改判）；
     *   三层守卫见 swing_control.h / swing_trans_table.c / swing_axis.c。
     */
    solve_ok = swing_angle_is_solve_valid();

    /* 【2026-12-02】解算失败去抖：SPI 电压抖动会导致偶发 NO_MATCH，
     * 连续 3 次（约 150 ms）失败才判编码器故障；成功一次即清零。 */
    if (solve_ok == 0U) {
        if (s_solve_fail_cnt < 3U) {
            s_solve_fail_cnt++;
        }
    } else {
        s_solve_fail_cnt = 0U;
        s_solve_reported = 0U;
    }

    if (solve_ok == 0U) {
        angle->last_position = angle->position;
        angle->position      = SWING_POS_UNKNOWN;
        update_position_flags(angle);

        /* 【2026-12-02】连续 3 次失败才报，且每次"失败串"只报一次 */
        if ((s_solve_fail_cnt == 3U) && (s_solve_reported == 0U)) {
            s_solve_reported = 1U;
            {
                abs_angle_state_t ast;

                abs_angle_get_state(&ast);
                LOG_FAULT("[Swing] angle solve INVALID (err=%d fail=%u), report encoder fault\n",
                          (int)ast.last_err, (unsigned)ast.fail_cnt);
            }

            /* 【2026-11-23】同步置 encoder_fault。
             * 状态机自己会进 FAULT 并停电机，但 HMI / 面板灯 / 一键前置条件
             * 读的都是这个字段——不写就等于"只停不报"：屏上不报故障，
             * 一键还能启动，而 SWING_EVT_SEQ_* 在 FAULT 态没有跳转行，
             * 于是筒不动、序列空跑超时。见 业务.md §13.8.5。 */
#if SWING_SOLVE_FAULT_ENABLE
            uint8_t was_fault = angle->enc_fault_reported;

            swing_angle_set_fault_source(angle, ENC_SRC_SOLVE, 1U);
            if ((was_fault == 0U) && (angle->enc_fault_reported != 0U)) {
                post_event(SWING_EVT_ENCODER_FAULT);
            }
#else
            /* 新架构：解算失败只标 position=UNKNOWN，不锁机。
             * 绝对位置不可信由 g_tube_abs_valid / position 表达。 */
#endif
        }

        /* 【2026-11-30 解耦】解算无效 ≠ 编码器无效。
         *
         * 筒角的"变化"来自 ABZ 增量，与游标解算无关：
         *   - 游标只决定"绝对基准是否可信" → position / flags / 限位 / 一键；
         *   - ABZ 增量决定"角度变化"       → current_angle_x10 / tube_rel。
         * 所以这里照常更新 current_angle_x10，只用 position=UNKNOWN 与
         * encoder_fault 表达"这个角不能当绝对角用"。
         *
         * 旧实现在此处冻结角度，只在"备用参考"回调成立时才降级更新
         * （该回调 2026-12-01 已删除）；而它又要求 encoder_fault==0 ——
         * 恰好被上面刚置的故障位否掉，降级通道永远不生效。结果是
         * "游标解不出"会连带把增量角度一起冻死（VOFA ch19 不动、手转电机无反应即此因）。
         *
         * 注意：position 仍为 UNKNOWN，限位/过零事件**不触发**
         *（那些是绝对语义，交给 swing_axis 的 clamp 兜底）。 */
        encoder_raw = angle->get_encoder(angle->user_data);
        angle->current_angle_x10 = calc_angle_from_encoder(encoder_raw,
                                                           angle->encoder_zero_offset);
        return;
    }

    /* ---- 1b. 解算恢复：清标志 + 投 CLEAR（2026-11-23）----
     *
     * 顺序：先清标志，再投事件。
     *   标志先清 → 状态帧 / 灯在同一拍内不会出现"已恢复但还报红"。
     * CLEAR 事件由状态机解释为 FAULT → IDLE：
     *   - 若仍在 FAULT（典型：故障后没动过）→ 正常回 IDLE；
     *   - 若操作员已靠手动转出 FAULT（Q30-a 允许）→ 该事件无跳转行，
     *     被忽略，无害。
     *
     * ⚠【启用 SPI 绝对式编码器前必读】业务.md §13.8.7 */
    if ((angle->enc_fault_src_mask & ENC_SRC_SOLVE) != 0U) {
        uint8_t was_fault = angle->enc_fault_reported;

        swing_angle_set_fault_source(angle, ENC_SRC_SOLVE, 0U);
        if ((was_fault != 0U) && (angle->enc_fault_reported == 0U)) {
            LOG_OK("[Swing] angle solve recovered, encoder fault cleared\n");
            post_event(SWING_EVT_ENCODER_FAULT_CLEAR);
        }
    }

    /* 读取编码器原始值 */
    encoder_raw = angle->get_encoder(angle->user_data);

    /* 计算角度 */
    angle->current_angle_x10 = calc_angle_from_encoder(encoder_raw,
                                                        angle->encoder_zero_offset);

    /* ---- 2. 过零开关刷新（REQ-017.1）----
     * 这里只维护 `need_zero_stop` 开关（供轴层 axis_zero_stop_guard() 读取，
     * 也让 t_swing 能看到当前配置）。
     *
     * 过零**事件**的投递已于 2026-12-01 移除：原来这里检测符号翻转并投
     * SWING_EVT_ZERO_REACHED，与轴层构成两套机制，实测导致
     * "按键未松就 Locking" 和 "过零后又跑 18°"。详见文件上方说明。
     *
     * 【P6 / B-8】每拍刷新开关（33 项线性查表，50ms 一次，开销可忽略），
     * 这样 `t_cfg set swing_zero_stop 0` 立即生效，现场不用重启。 */
    {
        int32_t zs = 1;

        if (sys_config_get_i32(CFG_ID_SWING_ZERO_STOP, &zs) == 0) {
            angle->need_zero_stop = (zs != 0) ? 1U : 0U;
        }
    }

    /* 更新位置 */
    angle->last_position = angle->position;
    angle->position = determine_position(angle);
    update_position_flags(angle);

    /* 处理位置变化（触发回调） */
    handle_position_change(angle);
}

void swing_angle_calibrate(swing_angle_t *angle, int32_t encoder_raw)
{
    SM_ASSERT_PTR(angle);
    SM_ASSERT_MSG(angle->is_initialized, "Swing angle not initialized");

    angle->encoder_zero_offset = encoder_raw;
    swing_angle_update(angle);
}

/* ============================================================
 * 【2026-11-25】编码器故障来源位掩码
 * ============================================================ */
void swing_angle_set_fault_source(swing_angle_t *angle, uint8_t src, uint8_t active)
{
    uint8_t old_fault;

    SM_ASSERT_PTR(angle);

    old_fault = angle->enc_fault_reported;

    if (active != 0U) {
        angle->enc_fault_src_mask |= src;
    } else {
        angle->enc_fault_src_mask &= (uint8_t)~src;
    }

    angle->enc_fault_reported = (angle->enc_fault_src_mask != 0U) ? 1U : 0U;

    if ((angle->enc_fault_reported != old_fault) &&
        (angle->on_fault_change != NULL)) {
        angle->on_fault_change(angle->enc_fault_reported);
    }
}

uint8_t swing_angle_get_fault_mask(const swing_angle_t *angle)
{
    SM_ASSERT_PTR(angle);
    return angle->enc_fault_src_mask;
}

void swing_angle_zero_here(swing_angle_t *angle)
{
    SM_ASSERT_PTR(angle);
    SM_ASSERT_MSG(angle->is_initialized, "Swing angle not initialized");

    /* 角度 = raw − offset ⇒ offset += 当前角度 后，当前位置即为 0°。
     * 【P9 / B-10】两点式对齐成功后的"筒角置 0"（业务.md §13.3 第 6 条）。 */
    angle->encoder_zero_offset += angle->current_angle_x10;
    swing_angle_update(angle);
}

/* ============================================================
 * 查询接口
 * ============================================================ */
swing_position_t swing_angle_get_position(const swing_angle_t *angle)
{
    SM_ASSERT_PTR(angle);
    SM_ASSERT_MSG(angle->is_initialized, "Swing angle not initialized");
    return angle->position;
}

uint8_t swing_angle_is_left_limit(const swing_angle_t *angle)
{
    SM_ASSERT_PTR(angle);
    return angle->is_at_left_limit;
}

uint8_t swing_angle_is_right_limit(const swing_angle_t *angle)
{
    SM_ASSERT_PTR(angle);
    return angle->is_at_right_limit;
}

uint8_t swing_angle_is_zero(const swing_angle_t *angle)
{
    SM_ASSERT_PTR(angle);
    return angle->is_at_zero;
}

uint8_t swing_angle_is_middle(const swing_angle_t *angle)
{
    SM_ASSERT_PTR(angle);
    return angle->is_at_middle;
}

int32_t swing_angle_get_value(const swing_angle_t *angle)
{
    SM_ASSERT_PTR(angle);
    return angle->current_angle_x10;
}

uint8_t swing_angle_is_safe(const swing_angle_t *angle)
{
    SM_ASSERT_PTR(angle);
    return (angle->position != SWING_POS_UNKNOWN) && angle->is_initialized;
}

swing_angle_t* swing_angle_get(void)
{
    return &g_swing_angle;
}
