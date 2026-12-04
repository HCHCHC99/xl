/**
 * @file    swing_init.c
 * @brief   回转控制统一初始化入口
 */

#include "swing_control.h"

/* 【2026-11-10 彩标 P2】回转初始化：注册失败=ERR，完成=OK */
#include "../log/log_color.h"
#include "swing_angle.h"
#include "swing_axis.h"
#include "../motor/motor.h"
#include "../motor/motor_config.h"
#include "../motor/drv/hw_encoder.h"      /* H1-A：ABZ 真实计数 */
#include "../angle/mech_cfg.h"            /* mech_div_round64 */
#include "../angle/mech_cfg_store.h"      /* mech_get_rt */
#include "../angle/abs_enc_monitor.h"     /* 2026-11-25：SPI 绝对编码器初值 */
#include "../angle/abs_angle.h"
#include "../param/param_store.h"
#include "swing_events.h"
#include "../sys_param/sys_param.h"
#include "../config/sys_config.h"
#include "../config/dir_config.h"        /* CFG_SWING_ANGLE_POLARITY 默认值 */
#include "framework/state_engine/sm_assert.h"
#include "../framework/manager/ctrl_manager.h"
#include "../service/input_sim.h"   /* 台架模拟（任务清单 §11） */
#include <rtthread.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================
 * 编码器读取函数（H1-A：改为 ABZ 真实计数）
 * ============================================================
 * 旧实现返回 motor->current_position，但该字段的写点被 MARK-13 注释，
 * 恒为 0，导致筒角/限位/过零全部失效。
 * H1-A 直接读 FOC 的 ABZ 计数，用 mech 的 out_num/out_den 换成 0.1°：
 *   angle_x10 = count * out_num / out_den
 * 仍用 swing_dir_polarity 统一“角度增大=右转”的符号。
 * 零点由 t_axis zero 写入 encoder_zero_offset（RAM）。
 * ============================================================ */
static int32_t swing_encoder_getter(void *user_data)
{
    motor_t *motor = (motor_t*)user_data;

    (void)motor;

#if (INPUT_SIM_ENABLE && SWING_ANGLE_SIM_ENABLE)
    /* 台架模拟优先：t_sim swing <x10> 直接给出 raw（0.1°）。 */
    if (input_sim_active(INPUT_SIM_SWING) != 0U) {
        return input_sim_value(INPUT_SIM_SWING);
    }
#endif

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
}

/* ============================================================
 * 解算有效性 → ctx.encoder_fault（2026-11-23 新增）
 * ------------------------------------------------------------
 * 这是 encoder_fault 的**唯一真实生产者**（另一个是台架 t_encfault）。
 * 单一口径：不管来源是解算失效还是将来的 SPI 掉线，都只写这一个字段，
 * 处置也完全一样（停机 + 关阀 + 抱闸 + 拦一键 + **禁止手动左右**，
 * 2026-11-24 变更；升降手动不受影响）。
 *
 * ⚠【启用 SPI 绝对式编码器前必读】业务.md §13.8.7
 *   SPI 看门狗落地时**不要**直接写 ctx.encoder_fault，必须走同一个入口，
 *   并把 1/0 语义升级为来源位掩码（SOLVE / SPI），否则两源互相覆盖。
 * ============================================================ */
static void swing_angle_fault_to_ctx(uint8_t fault)
{
    g_swing_obj.ctx.encoder_fault = (fault != 0U) ? 1U : 0U;

    LOG_WARN("[Swing] encoder_fault -> %u\n", (unsigned)g_swing_obj.ctx.encoder_fault);
}

/* ============================================================
 * 初始化
 * ============================================================ */
/* 从 sys_config 重新读取筒角 UI 反向。
 * 上电初始化调用一次；t_cfg save 后由 sys_config_after_save() 再调用一次，
 * 实现 msh 热修改（不需要重启）。 */
void swing_dir_polarity_reload(void)
{
    int32_t v = 0;

    if (sys_config_get_i32(CFG_ID_SWING_DIR_POLARITY, &v) == 0) {
        g_swing_dir_polarity = (v != 0) ? 1U : 0U;
    } else {
        g_swing_dir_polarity = CFG_SWING_ANGLE_POLARITY;
    }

    rt_kprintf("[SWING] ui invert = %u (%s)\n",
               (unsigned)g_swing_dir_polarity,
               (g_swing_dir_polarity != 0U) ? "INVERT"
                                            : "CANONICAL(FOC dir)");
}

/* sys_config_save() 的弱回调：保存完成后立即刷新运行期镜像。 */
void sys_config_after_save(void)
{
    swing_dir_polarity_reload();
}

int swing_init(void)
{
    rt_kprintf("[SWING] swing_init()\n");
    rt_err_t ret;
    sys_param_t *sys_param = sys_param_get();

    /* 0. 装载方向极性（2026-11-09 新增）
     *
     * 读取失败时保持 swing_control.c 的静态初值 0（正逻辑），
     * 这是"左转=减小角度"的默认约定，属安全侧默认。
     *
     * ⚠ 本项 flags = CFG_F_REQ_RESTART，运行中改不会立即生效，
     *   因为极性翻转会让正在转动的电机突然反向。
     */
    swing_dir_polarity_reload();

    /* 1. 初始化回转角度对象（绑定编码器 + 事件回调） */
    swing_angle_init_with_events(&g_swing_angle,
                                 sys_param->encoder_zero_raw,
                                 swing_encoder_getter,
                                 &g_swing_motor);

    /* 1a. 解算有效性 → ctx.encoder_fault（2026-11-23） */
    g_swing_angle.on_fault_change = swing_angle_fault_to_ctx;

    /* 1b. 【P6 / B-8】手动过零停车开关（TC-MAN-004）
     *  1 = 到 0° 停车 + 锁刹车，必须松开重按才继续（默认，对应用例）；
     *  0 = 手动可直接过零（旧行为，现场可退回）。
     * 开关只被轴层 axis_zero_stop_guard() 读取（对 jog 的 target 钳位）。 */
    {
        int32_t v = CFG_DEF_SWING_ZERO_STOP;

        if (sys_config_get_i32(CFG_ID_SWING_ZERO_STOP, &v) != 0) {
            v = CFG_DEF_SWING_ZERO_STOP;
        }
        g_swing_angle.need_zero_stop = (v != 0) ? 1U : 0U;
        rt_kprintf("[SWING] zero stop = %u (%s)\n",
                   (unsigned)g_swing_angle.need_zero_stop,
                   (g_swing_angle.need_zero_stop != 0U) ? "stop at 0deg, re-press"
                                                        : "pass through");
    }

    /* 1c. H1-A 轴适配层 */
    swing_axis_init();

    /* 1d. 2026-11-25：SPI 绝对编码器上电初值（3 次 ±2 LSB）
     *     仅建立监测状态；角度融合/零点在后续阶段接入。 */
    (void)0;   /* 2026-11-26 临时关闭 SPI 绝对编码器初始值：先排除 SPI 干扰 */
    /* (void)abs_enc_monitor_start(); */

    /* 2. 注册回转控制对象 */
    extern ctrl_manager_t g_ctrl_mgr;
    ret = swing_control_register(&g_ctrl_mgr);
    if (ret != 0) {
        LOG_ERR("[Swing] Register failed\n");
        return -1;
    }

    LOG_OK("[Swing] Initialized.\n");
    return 0;
}
//INIT_DEVICE_EXPORT(swing_init);

/* ============================================================
 * msh: t_tube_set <deg>
 *   把当前筒角设为指定值；不改电角度标定。
 * ============================================================ */
static void cmd_t_tube_set(int argc, char **argv)
{
    float    deg;
    int32_t  target_x10;
    int32_t  cur_x10;
    int32_t  abs_x10 = 0;

    if (argc < 2) {
        rt_kprintf("usage: t_tube_set <deg>   e.g. t_tube_set 0 / 50.0\n");
        return;
    }

    if (swing_axis_is_idle() == 0U) {
        rt_kprintf("[TUBE_SET] refused: swing not idle\n");
        return;
    }

    deg = strtof(argv[1], RT_NULL);
    target_x10 = (int32_t)((deg >= 0.0f) ? (deg * 10.0f + 0.5f)
                                        : (deg * 10.0f - 0.5f));

    /* 1. 先解算 abs_angle；失败则整体拒绝，不改任何 RAM */
    if (abs_angle_solve(RT_NULL) != ABS_ANGLE_OK ||
        abs_angle_get_x10(&abs_x10) != ABS_ANGLE_OK) {
        rt_kprintf("[TUBE_SET] refused: abs_angle invalid\n");
        return;
    }

    /* 2. 先写 AM 偏移；写失败也不改 RAM */
    if (param_store_abs_tube_offset_save_now(target_x10 - abs_x10) != 0) {
        rt_kprintf("[TUBE_SET] refused: AM save failed\n");
        return;
    }

    /* 3. 再更新 RAM 坐标 */
    cur_x10 = g_swing_angle.current_angle_x10;
    g_swing_angle.encoder_zero_offset += (cur_x10 - target_x10);
    swing_angle_update(&g_swing_angle);
    swing_axis_set_tube_x10(target_x10);
    abs_tube_abs_set(target_x10);

    rt_kprintf("[TUBE_SET] now=%ld.%ld deg (target=%ld x10), abs=%ld\n",
               (long)(target_x10 / 10), (long)(abs(target_x10 % 10)),
               (long)target_x10, (long)abs_x10);
}
MSH_CMD_EXPORT_ALIAS(cmd_t_tube_set, t_tube_set, set current tube angle);
