/**
 * @file    swing_control.c
 * @brief   回转控制对象实现
 */

#include "swing_control.h"

/* 【2026-11-10 彩标 P2】回转控制注册：失败=ERR，成功=OK */
#include "../log/log_color.h"
#include "swing_actions.h"
#include "../motor/motor.h"
#include "../motor/motor_config.h"
#include "../mode/sys_mode.h"
#include "framework/state_engine/sm_assert.h"
#include "app_event.h"
#include <string.h>
#include <rtthread.h>

/* ============================================================
 * 全局对象实例
 * ============================================================ */
swing_control_t g_swing_obj;
extern motor_t g_swing_motor;

/* ============================================================
 * 方向极性（默认正逻辑，swing_init 时由 sys_config 覆盖）
 * ============================================================ */
uint8_t g_swing_dir_polarity = 0U;


/* ============================================================
 * 外部引用
 * ============================================================ */
extern const StateMachineConfig_t g_swing_config;

/* ============================================================
 * 初始化并注册
 * ============================================================ */
int swing_control_register(ctrl_manager_t *mgr)
{
    rt_err_t ret;

    SM_ASSERT_PTR(mgr);

    /* 1. 初始化上下文 */
    memset(&g_swing_obj.ctx, 0, sizeof(swing_context_t));
    g_swing_obj.ctx.motor_ptr = &g_swing_motor;
    g_swing_obj.ctx.angle_ptr = &g_swing_angle;

    /* 2. 绑定状态机指针 */
    g_swing_obj.base.sm = &g_swing_obj.sm_instance;

    /* 3. 单线程运行时配置 */
    ctrl_obj_runtime_cfg_t runtime = {
        .use_thread  = 0,
        .thread_prio = 0,
        .stack_size  = 0,
        .mq_size     = 0,
    };

    /* 4. 初始化控制对象 */
    ret = control_object_init(&g_swing_obj.base,
                              "SwingControl",
                              CTRL_OBJ_TYPE_SWING,
                              &g_swing_config,
                              &g_swing_obj.ctx,
                              &runtime);
    if (ret != RT_EOK) {
        LOG_ERR("[Swing] control_object_init failed (%d)\n", ret);
        return -1;
    }

    /* 5. 注册到管理器 */
    ret = ctrl_manager_register(mgr, &g_swing_obj.base);
    if (ret != 0) {
        LOG_ERR("[Swing] ctrl_manager_register failed (%d)\n", ret);
        return -1;
    }

    LOG_OK("[Swing] Control registered.\n");
    return 0;
}

/* ============================================================
 * 开关状态更新（由 CAN 解析层调用）
 * ============================================================ */
void swing_control_update_switch(uint8_t left, uint8_t right)
{
    swing_context_t *hctx = &g_swing_obj.ctx;

    /* 上升沿检测 */
    uint8_t left_rising  = (left  && !hctx->prev_left_sw)  ? 1U : 0U;
    uint8_t right_rising = (right && !hctx->prev_right_sw) ? 1U : 0U;

    /* 更新按键状态 */
    hctx->left_sw_pressed  = left;
    hctx->right_sw_pressed = right;
    hctx->prev_left_sw     = left;
    hctx->prev_right_sw    = right;

    /* 方向登记：实际事件由 hdl_panel_switch 统一投递（经互斥量仲裁） */
    if (left_rising != 0U) {
        hctx->pending_dir = 1;
    }
    if (right_rising != 0U) {
        hctx->pending_dir = 2;
    }

    /* 【2026-12-03】电平量 cur_dir：每帧按真实按键状态算，供 prepare() 取方向。
     * 原先 prepare() 只读 pending_dir（上升沿量、且从不清零），
     * 一旦某个上升沿被 300ms 反向互斥吞掉，方向就永久停在旧值 →
     * 表现为"按左、按右都朝同一方向转"。 */
    if ((left != 0U) && (right == 0U)) {
        hctx->cur_dir = 1;
    } else if ((right != 0U) && (left == 0U)) {
        hctx->cur_dir = 2;
    } else {
        hctx->cur_dir = 0;      /* 全松开 / 双按 → 无有效方向 */
    }
}

/* 【2026-12-03】左右同时按下 = 停止：取消挂起的重放请求。
 * 只清挂起标志，不动正在执行的动作——运行中双按会由键盘层
 * 输出 0/0 触发 UP 事件，走正常的减速锁闸路径。 */
void swing_control_cancel_pending(void)
{
    swing_context_t *hctx = &g_swing_obj.ctx;

    hctx->rev_req  = 0U;
    hctx->rev_held = 0U;
    hctx->rev_step = 0U;
}

/* 【2026-12-05】原始左右键（滤波前）：
 *   双按       → 置 double_press，并清掉挂起重放；
 *   两键全松   → 解除 double_press；
 *   只剩一键   → 保持 double_press（它是双按的延续）。
 * 停车逻辑据此区分"双按后松手"和"真正的短按"：
 * 双按期间剩余键松开不补短步，避免多走一步。 */
void swing_control_update_raw_keys(uint8_t left, uint8_t right)
{
    swing_context_t *hctx = &g_swing_obj.ctx;

    if ((left != 0U) && (right != 0U)) {
        hctx->double_press = 1U;
        swing_control_cancel_pending();
    } else if ((left == 0U) && (right == 0U)) {
        hctx->double_press = 0U;
    }
}

/* ============================================================
 * 查询接口
 * ============================================================ */
swing_context_t* swing_control_get_context(void)
{
    return &g_swing_obj.ctx;
}

swing_state_t swing_control_get_state(void)
{
    return (swing_state_t)StateMachine_GetState(&g_swing_obj.sm_instance);
}
