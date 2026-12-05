/**
 * @file    param_defaults.h
 * @brief   参数默认值唯一归口（2026-11-24 新增）
 *
 * 目的：慢区（SYSTEM / MOTION / ANGLE_MECH / DEVICE）与快区（FAST）的
 *       **出厂默认值集中在这一个文件**，避免同一个数字散落在
 *       `sys_config.c` / `param_store.c` / `sys_param.c` / `mech_cfg.h` /
 *       `device_info.c` 里各写一遍、改一处忘一处。
 *
 * 约定：
 *   - 这里只放**编译期常量宏**，不产生代码、不占 RAM；
 *   - 只放"出厂默认值"，不放运行时状态；
 *   - 已经被 `sys_config` 表接管的项，表内默认列引用本文件的宏；
 *   - 新增参数时先在本文件加宏，再在存储/表里引用。
 *
 * 迁移状态（2026-11-24）：
 *   ✅ 快区 FAST（param_store.c : defaults_fast）
 *   ✅ 角度/机械 ANGLE_MECH（param_store.c : defaults_am、sys_param.c、mech_cfg.h）
 *   ✅ 设备 DEVICE（device_info.c）
 *   ✅ 方向（dir_config.h）
 *   ✅ 新增位置环可调参数（sys_config 0x0B09~0x0B0C）
 *   ⏳ 慢区 SYSTEM/MOTION 其余 121 项（Phase 2，仍在 sys_config.c 表内）
 */

#ifndef __PARAM_DEFAULTS_H
#define __PARAM_DEFAULTS_H

/* ============================================================
 * 一、快区 FAST（ABZ 对齐 / 筒角快照）
 * ============================================================ */
#include "../motor/foc/cfg_motor.h"   /* 板型相关：CPR / 极对数 */
#include "protect_cfg.h"              /* PRT_* 保护参数统一入口 */

#define PDEF_FAST_CPR               CFG_ENCODER_CPR
#define PDEF_FAST_POLE_PAIRS        CFG_MOTOR_POLE_PAIRS
#define PDEF_FAST_ELEC_DIR          1
#define PDEF_FAST_DIFF_TOL_COUNTS   5

/* ============================================================
 * 二、角度 / 机械（ANGLE_MECH）
 * ============================================================ */
#define PDEF_LIFT_ZERO_MV           2500U   /* 0° = 2.5V（+60°=5V, -60°=0V） */
#define PDEF_LIFT_SLOPE_DIR         (+1)     /* 斜率方向：+1=角度增大电压增大；-1=反向（慢区可改） */
#define PDEF_TEETH_TYPE             0U      /* 0 = TEETH_UNSET */

#define PDEF_MECH_ENC_SEL           1U      /* 0=41:42:43 1=55:56:57 */
#define PDEF_MECH_IIN_SEL           1U      /* 0=136.6 1=216 */
#define PDEF_MECH_IOUT_SEL          0U      /* 0=13T 1=14T 2=11T */

#define PDEF_MECH_Z0                55U
#define PDEF_MECH_Z1                56U
#define PDEF_MECH_Z2                57U
#define PDEF_MECH_IIN               216
#define PDEF_MECH_IIN_DEN           1
#define PDEF_MECH_IOUT_NUM          65
#define PDEF_MECH_IOUT_DEN          13
#define PDEF_MECH_POLE_PAIRS        CFG_MOTOR_POLE_PAIRS
/* 机械行程（角度解算合法域），与"业务软限位"是两件事：
 * 业务软限位见 swing_angle（−1010/+2160），这里保持 solver 域 −1000/+2150。 */
#define PDEF_MECH_OUT_MIN_X10       (-1000)
#define PDEF_MECH_OUT_MAX_X10       2150

/* ============================================================
 * 三、设备信息（DEVICE）
 * ============================================================ */
#define PDEF_DEV_SN                 "JC_202610080001"
#define PDEF_DEV_NAME               "JC_BLDC_Controller"

/* ============================================================
 * 四、方向（dir_config.h）
 * ============================================================ */
#define PDEF_FOC_POS_DIR            1       /* 0: ch0↑=CCW  1: ch0↑=CW */
#define PDEF_SWING_ANGLE_DIR        0       /* 0: UI 不反向 1: UI 反向（内部以 FOC 方向为准） */

/* ============================================================
 * 五、业务层位置环默认参数（swing_axis）
 * ============================================================ */
#define PDEF_AXIS_VMAX_JOG          PRT_AXIS_VMAX_JOG
#define PDEF_AXIS_VMAX_ABS          PRT_AXIS_VMAX_ABS
#define PDEF_AXIS_STEP_X10          PRT_AXIS_STEP_X10
#define PDEF_AXIS_ACCEL_JOG_STEP    PRT_AXIS_ACCEL_JOG_STEP
#define PDEF_AXIS_ACCEL_JOG_CONT    PRT_AXIS_ACCEL_JOG_CONT
#define PDEF_AXIS_ACCEL_ABS         PRT_AXIS_ACCEL_ABS
#define PDEF_AXIS_DEC_JOG           PRT_AXIS_DEC_JOG
#define PDEF_AXIS_DEC_ABS           PRT_AXIS_DEC_ABS
#define PDEF_AXIS_STOP_MARGIN_X10   PRT_AXIS_STOP_MARGIN_X10
/* 【2026-12-05】位置环 iq 限幅的唯一来源是 FOC 那份宏；
 * PRT_AXIS_IQ_LIMIT_PH_MA 已删除（从未参与控制，只在此处做显示默认值）。 */
#define PDEF_AXIS_IQ_LIMIT_MA       ((int)PRT_FOC_POS_IQ_LIMIT_PH_MA)

#endif /* __PARAM_DEFAULTS_H */
