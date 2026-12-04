/**
 * @file    sys_reset.c
 * @brief   `reset` —— 软件复位（NVIC SYSRESETREQ）
 *
 * 2026-11-24 用户要求：
 *   - 不写 Flash（不保存参数）；
 *   - WORK 模式也要能用（因此门禁用 DIAG_READ，WORK 表里有）；
 *   - 复位后不需要打印/确认复位原因，执行即重启。
 *
 * 安全顺序：先把电机/抱闸/举升阀收口，再复位。
 *   ——复位瞬间 PWM、抱闸、阀输出都是随机的，不能带速复位。
 */

#include <rtthread.h>
#include <finsh.h>

#include "hc32_ll.h"                    /* NVIC_SystemReset() */
#include "../mode/sys_caps.h"
#include "../motor/foc/core/foc_run.h"
#include "../swing/swing_axis.h"
#include "../hw/hw_brake.h"
#include "../bsp/bsp_brake.h"           /* g_swing_brake 实例 */
#include "../lift/lift_control.h"
#include "../framework/core/obj_base.h" /* control_object_process() */
#include "../app_event.h"               /* LIFT_EVT_SEQ_STOP */

static void cmd_reset(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    /* DIAG_READ：MAINT / WORK / FACTORY 都有，现场任何模式都能复位；
     * 想彻底禁掉某模式，改这里的 cap 即可。 */
    if (sys_cap_require(SYS_CAP_DIAG_READ, "reset") == 0U) {
        return;
    }

    rt_kprintf("[SYS] reset requested: stop motion, lock brake, reset (no flash write)\n");

    /* 1) 回转：FOC 回 IDLE + 抱闸（复用动作层收口，避免带速复位） */
    Foc_Run_SetMode(FOC_RUN_IDLE);
    swing_axis_abort();
    (void)hw_brake_lock(&g_swing_brake);

    /* 2) 举升：走状态机 SEQ_STOP，exit 里关阀 */
    control_object_process(&g_lift_obj.base, LIFT_EVT_SEQ_STOP);

    /* 3) 给 SEGGER RTT 主机 100 ms 把最后几行拉走（RTT 是主机轮询） */
    rt_thread_mdelay(100);

    /* 4) 软复位：SYSRESETREQ；不写 Flash、不保存参数 */
    NVIC_SystemReset();
}

MSH_CMD_EXPORT_ALIAS(cmd_reset, reset, software reset (NVIC SYSRESETREQ, no flash write));