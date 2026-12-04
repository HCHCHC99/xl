/**
 * @file    swing_control.h
 * @brief   回转控制对象
 */

#ifndef __SWING_CONTROL_H
#define __SWING_CONTROL_H

#include <stdint.h>
#include "../framework/core/control_object.h"
#include "../framework/manager/ctrl_manager.h"
#include "swing_angle.h"
#include "hw_objects.h"
#include "../motor/motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 状态枚举
 * ============================================================ */
typedef enum {
    H_STATE_IDLE = 0,           /* 空闲 */
    H_STATE_UNLOCKING,          /* 刹车盘解锁中 */
    H_STATE_LEFT_RUNNING,       /* 左转中 */
    H_STATE_RIGHT_RUNNING,      /* 右转中 */
    H_STATE_LOCKING,            /* 刹车盘锁止中 */
    H_STATE_FAULT,              /* 故障 */
    H_STATE_MAX
} swing_state_t;

/* ============================================================
 * 编码器故障：单一口径，不分级（2026-11-23 用户裁定）
 * ------------------------------------------------------------
 * 无论来源是哪种 —— 绝对式通道（SPI/RS485）无响应、ABZ 无脉冲/
 * 相位异常、回读值与推算值不符 —— 一律按**同一个故障**处置：
 *
 *   encoder_fault = 1
 *     → 立即停机、关阀、抱闸（swing_act_enter_fault → swing_axis_abort：FOC IDLE + 锁闸）
 *     → 拦截一键序列（seq_check_precondition 第 4 条）
 *     → **禁止一切回转动作，含手动左右**（2026-11-24 需求变更）
 *       FAULT 态不再保留 LEFT_DOWN/RIGHT_DOWN 跳转，解锁入口与轴层
 *       各有一道守卫，见 swing_trans_table.c / swing_actions.c / swing_axis.c。
 *       旧口径 Q30-a（2026-11-10）"报故障但不影响手动"**已作废**。
 *       升降手动不受影响（它不依赖回转编码器）。
 *
 * 为什么不分级：分级的前提是"ABZ 还能推算电角度，可降级运行"，
 * 但增量通道一旦失去绝对基准，长时间运行会累积漂移，而本机是
 * 重载回转机构（筒 1° ≈ 电机 3 圈，i_total=1080），漂移的代价
 * 是撞限位甚至撞机构——不值得为"少停一次"冒这个风险。
 *
 * 诊断需要区分来源时看日志（将来由 SPI 看门狗与 ABZ 检测各自打印），
 * 标志位不再细分。显示层同样只有 1 bit（0x18FF11D1.encoder_sta），
 * 与 TC-LED-002/008 的"编码器故障红闪"一致。
 * ============================================================ */

/* ============================================================
 * 超限拦截方向掩码
 * ============================================================ */
#define SWING_FORBID_LEFT    (1 << 0)
#define SWING_FORBID_RIGHT   (1 << 1)

/* ============================================================
 * 逻辑方向（2026-11-09 新增）
 * ------------------------------------------------------------
 * 【为什么不直接用"左/右"】
 *   序列里的 SWING_MOVE_TO 是按**角度目标**决策的，
 *   它需要表达的是"增大角度"还是"减小角度"，而不是"左"或"右"。
 *   手动按键才是"左/右"语义。
 *
 *   二者在**正逻辑**下等价（左=减小、右=增大），
 *   但引入极性配置后可能相反。所以内部统一用"角度增减意图"。
 *   电机转向现由 swing_axis 位置环直接给 rev 目标；极性在
 *   `axis_angle_to_rev()` 与编码器取值处生效。
 *
 * 【取值与正常逻辑的对应】
 *   SWING_DIR_DECREASE(1) 意图减小角度 → 正逻辑下 = 左转 = MOTOR_DIR_CW
 *   SWING_DIR_INCREASE(2) 意图增大角度 → 正逻辑下 = 右转 = MOTOR_DIR_CCW
 *
 *   ⚠ 1/2 的数值刻意与历史代码的 dir==1(左)/dir==2(右) 一致，
 *     这样所有既有调用点传入的 1/2 语义不变，无需改动。
 * ============================================================ */
#define SWING_DIR_DECREASE   1      /* 意图减小角度（正逻辑=左转） */
#define SWING_DIR_INCREASE   2      /* 意图增大角度（正逻辑=右转） */

/* ============================================================
 * 方向极性（配置项 CFG_ID_SWING_DIR_POLARITY 的运行期镜像）
 * ------------------------------------------------------------
 *   0 = 正逻辑：左转→减小角度，右转→增大角度（默认）
 *   1 = 负逻辑：左转→增大角度，右转→减小角度
 * 由 swing_init() 从 sys_config 装载。
 * ============================================================ */
extern uint8_t g_swing_dir_polarity;

/* ============================================================
 * 上下文结构
 * ============================================================ */
typedef struct {
    /* ----- 硬件依赖 ----- */
    motor_t      *motor_ptr;
    swing_angle_t *angle_ptr;

    /* ----- 手动开关状态 ----- */
    uint8_t left_sw_pressed;
    uint8_t right_sw_pressed;

    uint8_t prev_left_sw;       /* 上次的左键状态（上升沿检测） */
    uint8_t prev_right_sw;      /* 上次的右键状态 */

    /* ----- 超限拦截 ----- */
    uint8_t forbidden_dirs;     /* 禁止方向掩码 */

    /* ----- 故障状态 ----- */
    uint8_t encoder_fault;      /* 非 0 = 有故障；任何来源都走同一处置（见上） */

    /* ----- 序列控制（阶段4预留；当前只被 enter_idle 清零，无读取者） ----- */
    uint8_t from_sequence;

    /* ----- 刹车盘：解锁目标方向（1=左, 2=右） ----- */
    uint8_t pending_dir;

    /* 【2026-12-03】当前"实际按住"的方向（1=左, 2=右, 0=没按/双按）
     * 与 pending_dir 的区别：
     *   pending_dir 只在上升沿更新，且永不清零 → 一旦漏判一个上升沿就永久卡住；
     *   cur_dir 是电平量，每帧按"哪个键真的按着"算，用于 prepare() 取方向。
     * 这样即使上升沿被互斥过滤吞掉，方向也不会跑反。 */
    uint8_t cur_dir;

    /* 【2026-12-03】换向挂起（修"松手还在减速时按反方向 → 指令被丢弃"）
     * ------------------------------------------------------------
     * stop_dir : 本次停车开始时电机正在转的方向（进 LOCKING 时抓取）
     * rev_req  : 停车过程中检测到的"反方向请求"（0=无）
     * LOCKING 态没有 LEFT_DOWN/RIGHT_DOWN 跳转项，事件会被状态机丢弃；
     * 而按键一直按着时又不会产生新的上升沿 → 必须在这里补记，
     * 等抱闸锁止、回到 IDLE 时自动重新起步。 */
    uint8_t stop_dir;
    uint8_t rev_req;

    /* 【2026-12-03】rev_req 的补充信息，用于区分"长按/短按"：
     *   rev_held : 1=挂起期间键仍按着（长按 → 停稳后持续跑）
     *              0=挂起期间已松开（短按 → 停稳后只走一步）
     *   rev_step : 短按重放标志，等轴真正进 POSITION 后自动补一个 UP */
    uint8_t rev_held;
    uint8_t rev_step;

    /* 【2026-12-05】双按保护：
     * 1 = 本次操作出现过左右同时按下，且尚未两键全松。
     * 双按导致停车后，剩余键在停车期间松开不再补"短按一步"，
     * 只有停稳时仍按住才按长按重放；要短步必须两键全松后重新按。 */
    uint8_t double_press;
} swing_context_t;

/* ============================================================
 * 回转控制对象
 * ============================================================ */
typedef struct {
    control_object_t base;
    StateMachine_t   sm_instance;
    swing_context_t   ctx;
} swing_control_t;

/* ============================================================
 * 外部引用
 * ============================================================ */
extern swing_control_t g_swing_obj;

/* ============================================================
 * API
 * ============================================================ */

int swing_control_register(ctrl_manager_t *mgr);

void swing_control_update_switch(uint8_t left, uint8_t right);

/* 【2026-12-03】左右同时按下 = 停止：
 * 清掉"停稳后自动重放"的挂起请求，避免双按之后车又自己跑起来。 */
void swing_control_cancel_pending(void);

/* 【2026-12-05】原始左右键（滤波前）：
 * 双按时置 double_press 并清挂起重放；两键全松才解除。
 * 用于区分"双按松手"和"剩余键短按"，避免多补一步。 */
void swing_control_update_raw_keys(uint8_t left, uint8_t right);

swing_context_t* swing_control_get_context(void);

swing_state_t swing_control_get_state(void);

#ifdef __cplusplus
}
#endif

#endif /* __SWING_CONTROL_H */
