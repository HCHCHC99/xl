/**
 * @file    bsp_brake_config.c
 * @brief   刹车盘配置表
 */

#include "bsp_brake.h"
#include "../hw/hw_brake.h"
#include "../config/time_cfg.h"      /* 时间常量集中表：TCFG_BRAKE_* */

/* ============================================================
 * 回转轴刹车盘配置
 * ============================================================ */
const hw_brake_cfg_t g_swing_brake_cfg = {
    .name       = "swing_brake",
    .priv       = &g_bsp_brake_priv,
    .unlock_ms  = TCFG_BRAKE_UNLOCK_MS,
    .lock_ms    = TCFG_BRAKE_LOCK_MS,
    .timeout_ms = TCFG_BRAKE_TIMEOUT_MS,
};
