/**
 * @file    bsp_brake_config.c
 * @brief   刹车盘配置表
 */

#include "bsp_brake.h"
#include "../hw/hw_brake.h"
#include "../config/time_cfg.h"      /* 时间常量集中表：TCFG_BRAKE_* */
#include "../config/sys_config.h"    /* P4：抱闸时间从 SYSTEM 慢区覆盖 */
#include <rtthread.h>

/* ============================================================
 * 回转轴刹车盘配置
 * ============================================================ */
hw_brake_cfg_t g_swing_brake_cfg = {
    .name       = "swing_brake",
    .priv       = &g_bsp_brake_priv,
    .unlock_ms  = TCFG_BRAKE_UNLOCK_MS,
    .lock_ms    = TCFG_BRAKE_LOCK_MS,
    .timeout_ms = TCFG_BRAKE_TIMEOUT_MS,
};

/* P4：从 SYSTEM 慢区覆盖抱闸时间；必须在 hw_brake_init() 之前调用。
 * 只改时间字段，name/priv 保持编译期常量。 */
void bsp_brake_cfg_load(void)
{
    int32_t v;

    v = 0;
    if ((sys_config_get_i32(CFG_ID_PROT_AXIS_BRAKE_UNLOCK_MS, &v) == 0) && (v > 0)) {
        g_swing_brake_cfg.unlock_ms = (uint32_t)v;
    }
    v = 0;
    if ((sys_config_get_i32(CFG_ID_PROT_AXIS_BRAKE_LOCK_MS, &v) == 0) && (v > 0)) {
        g_swing_brake_cfg.lock_ms = (uint32_t)v;
    }
    v = 0;
    if ((sys_config_get_i32(CFG_ID_PROT_AXIS_BRAKE_TIMEOUT_MS, &v) == 0) && (v > 0)) {
        g_swing_brake_cfg.timeout_ms = (uint32_t)v;
    }

    rt_kprintf("[Brake] cfg: unlock=%lums lock=%lums timeout=%lums\r\n",
               (unsigned long)g_swing_brake_cfg.unlock_ms,
               (unsigned long)g_swing_brake_cfg.lock_ms,
               (unsigned long)g_swing_brake_cfg.timeout_ms);
}
