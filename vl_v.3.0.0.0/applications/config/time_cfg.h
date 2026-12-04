/**
 * @file  time_cfg.h
 * @brief 全局时间常量（ms）—— 所有"等待类"参数集中在这里
 *
 * 【为什么集中管理】
 *   起动延迟、抱闸推定时间、对齐保持时间这类参数会被反复调整，
 *   以前散落在 bsp_brake_config.c / encoder_calib.c / swing_axis.c 里，
 *   既难找、也容易改漏（同一个数在几个文件里各写一遍）。
 *   现在统一在这里定义，.c 里只引用名字，**不要再写裸数字**。
 *
 * 【起动（停→动）时序账】
 *   按键 → 抱闸解锁 TCFG_BRAKE_UNLOCK_MS → 进位置环
 *        → 最多等 TCFG_AXIS_TARGET_DIV × TCFG_AXIS_TICK_MS 做第一次目标刷新
 *   2026-12-01 起不再有 500ms 门限与"每次起动的一点式对齐"，
 *   典型 350~400ms；要压到 200ms 以内只能动 TCFG_BRAKE_UNLOCK_MS。
 *
 * 【改动前必读】
 *   1) 抱闸 unlock_ms 是**开环推定**（没有到位反馈）。压到机械释放时间以下，
 *      位置环会顶着闸出力 → 电流尖峰 / 撞响 / 可能触发堵转保护。
 *      每改一档都要台架实测：听声音 + 看起动瞬间 iq/rpm 有没有先抖。
 *   2) 一点式对齐的 hold 时间影响 dev1_elec_offset 的重复性，
 *      低于 120ms 后建议连测 3 次 `focmode 3` 确认 offset 稳定（±30 counts 内）。
 */

#ifndef __TIME_CFG_H
#define __TIME_CFG_H

#include "protect_cfg.h"

/* ============================================================
 * 抱闸（用在 bsp_brake_config.c）
 * ------------------------------------------------------------
 * 起动延迟的第一大头：按键 → 解闸 → 推定解锁。
 * 2026-12-01 之前的推定为 250/100/500。
 * ============================================================ */
#define TCFG_BRAKE_UNLOCK_MS        PRT_AXIS_BRAKE_UNLOCK_MS
#define TCFG_BRAKE_LOCK_MS          PRT_AXIS_BRAKE_LOCK_MS
#define TCFG_BRAKE_TIMEOUT_MS       PRT_AXIS_BRAKE_TIMEOUT_MS

/* ============================================================
 * 回转轴时序（用在 swing_axis.c）
 * ============================================================ */
#define TCFG_AXIS_TICK_MS            PRT_AXIS_TICK_MS
#define TCFG_AXIS_TARGET_DIV         PRT_AXIS_TARGET_DIV
#define TCFG_AXIS_STOP_TIMEOUT_MS    PRT_AXIS_STOP_TIMEOUT_MS
#define TCFG_AXIS_JOG_WAIT_MS        PRT_AXIS_JOG_WAIT_MS

/* 点动"超前量"调度：前 STEP 段用单步（微动），到 FULL 时刻跑满刹车距离 */
#define TCFG_JOG_LEAD_STEP_MS        PRT_AXIS_JOG_LEAD_STEP_MS
#define TCFG_JOG_LEAD_FULL_MS        PRT_AXIS_JOG_LEAD_FULL_MS

/* ============================================================
 * 电角度对齐（用在 encoder_calib.c）
 * ------------------------------------------------------------
 * 只在开机 focmode 3 / 台架自动对齐时跑，**不在每次起动里跑**。
 * ============================================================ */
#define TCFG_ALIGN_VOLT_X100         70    /* 一点式对齐电压 0.70 V */
#define TCFG_ALIGN_HOLD_MS          100U   /* α 矢量保持时间 */
#define TCFG_ALIGN_RAMP_MS          500U   /* 升压斜坡时间 */

#define TCFG_ALIGN7_VOLT_X100       130    /* mode7 斜坡对齐电压 1.30 V */
#define TCFG_ALIGN7_RAMP_MS         500U
#define TCFG_ALIGN7_HOLD_MS         500U

#endif /* __TIME_CFG_H */
