/**
 * @file    swing_axis.h
 * @brief   回转轴适配层（H1-A）
 *
 * 职责（唯一 PWM/FOC 业务出口）：
 *   1. 手动左/右：位置环超前量跟随（target = 当前角 ± lead，lead = 刹车距离；短按仍用单步）
 *   2. 每次停→动：解锁抱闸（~250ms）→ 直接进位置环（2026-12-01 起不再做一点式对齐）
 *   3. 松开/停止：位置环减速到 in_pos → FOC IDLE → 物理抱闸锁止
 *   4. 限位/零点 guard、t_axis/t_axis zero 诊断
 *
 * 不负责：离合、SPI 绝对编码器。
 */

#ifndef __SWING_AXIS_H
#define __SWING_AXIS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 方向：与 swing_control 的 pending_dir 一致 */
#define SWING_AXIS_DIR_LEFT     1U
#define SWING_AXIS_DIR_RIGHT    2U

typedef enum {
    SWING_AXIS_IDLE = 0,
    SWING_AXIS_WAIT_BRAKE,      /* 等物理抱闸推定解锁 */
    SWING_AXIS_ALIGN,           /* 已停用（起动不再对齐，保留编号） */
    SWING_AXIS_GATE,            /* 已停用（500ms 门限已移除，保留编号） */
    SWING_AXIS_POSITION,        /* 位置环增量跟随 */
    SWING_AXIS_STOPPING,        /* 松开后等 in_pos / 低速 */
    SWING_AXIS_LOCK_WAIT,       /* 等物理抱闸推定锁止 */
    SWING_AXIS_FAULT,
} swing_axis_state_t;

void    swing_axis_init(void);

/* 手动按键按下（enter_unlocking 时调用），记录起动计时起点 */
void    swing_axis_prepare(uint8_t dir);

/* 进入 LEFT/RIGHT_RUNNING 时调用；返回 0 = 拒绝（未置零/方向被限） */
uint8_t swing_axis_start(void);

/* 松开/停止；进入 LOCKING 时调用。位置环会先走完最后一个增量。 */
void    swing_axis_stop(void);

/* 故障/急停：立即 FOC IDLE + 锁抱闸 */
void    swing_axis_abort(void);

/* 【H1-B】中止绝对移动：不再追原目标，就地减速停（超时/中断用）。
 * 与 stop() 的区别：stop() 用于"正常走完这一步"（会继续到目标再停），
 * abort_move() 用于"不要了"，目标改成当前角，减速后锁闸。 */
void    swing_axis_abort_move(void);

/* 50ms tick，由 swing_act_tick_check() 调用 */
void    swing_axis_tick(void);

/* t_axis zero：当前筒角置 0，并让位置环零点一致 */
void    swing_axis_zero_here(void);

/* t_tube_set：把当前筒角设为 target_x10（0.1°） */
void    swing_axis_set_tube_x10(int32_t target_x10);

/* 观测 */
swing_axis_state_t swing_axis_get_state(void);
uint8_t swing_axis_is_idle(void);
const char *swing_axis_state_name(swing_axis_state_t st);

/* t_axis vmax 的运行期覆盖值；0 = 未覆盖（2026-12-05，给 t_cfg 交叉校验用） */
int32_t swing_axis_vmax_override(void);

/* 【H1-B，2026-11-24】"相对本次零点"的筒角与参考有效性
 * ------------------------------------------------------------------
 * reference_valid = 1 表示“允许按绝对角动作”（本次上电已置零且无编码器
 * 故障）。⚠ 它**不**代表角度值可用，不要用它门禁角度更新
 *（角度由 ABZ 无条件更新）。
 * 注意：这个角**不跨上电**（零点在 RAM），也不是绝对角；
 * SPI 绝对编码器上线后由绝对角取代（业务.md §15.20）。 */
uint8_t swing_axis_reference_valid(void);
int32_t swing_axis_get_angle_x10(void);
uint8_t swing_axis_is_busy(void);      /* 非 IDLE 即忙（含对齐/门限/定位/停止） */
uint8_t swing_axis_get_dir(void);      /* 1=LEFT 2=RIGHT 0=未定，供状态帧取转向 */

/* 绝对定位主入口（一键 / 序列 / 校准共用）；DYNO 测功模式下拒绝。 */
/* 【2026-12-02】用 SPI 解算出的绝对筒角对齐 ABZ 链零点。
 * 上电 acquire 成功 / 故障恢复 / CAN 标定后调用；之后 axis_tube_x10()
 * 恒等于绝对筒角，ABZ 增量继续维护。 */
void    swing_axis_sync_zero_from_abs(int32_t tube_abs_x10);

int32_t swing_axis_move_to(int32_t angle_x10);

#ifdef __cplusplus
}
#endif

#endif /* __SWING_AXIS_H */
