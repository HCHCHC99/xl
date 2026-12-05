/**
 *******************************************************************************
 * @file  protect_cfg.h
 * @brief 保护参数统一默认值入口（P1）
 *
 *        规则：
 *          1) 所有保护阈值/时间只在这里写默认值，模块里只引用 PRT_*；
 *          2) 本文件不 include 任何工程头，避免循环依赖；
 *          3) P1 只搬参数、不改行为——下列数值与搬移前的代码逐项一致。
 *
 *        分层：
 *          L1 FOC 自保护：过流、堵转、电流/速度/位置限幅
 *          L2 轴安全：软限位、过零、抱闸、停止超时、点动超前
 *          L3 业务策略：UV、通信、整车、举升、校准
 *
 *        单位约定：
 *          _A / _A10 / _V / _MV / _RPM / _MS / _X10 / _REV / _MA
 *        电流域约定：
 *          _PH_A / _PH_MA = 相电流（iu/iv/iw 或 d/q）
 *          _BUS_A10       = 母线电流（CH3，0.1A）
 *******************************************************************************
 */

#ifndef PROTECT_CFG_H
#define PROTECT_CFG_H

/* ============================================================
 * 0. 调试开关
 * ============================================================ */
#ifndef PROTECT_CAN_DEBUG_ENABLE
#define PROTECT_CAN_DEBUG_ENABLE    1   /* 0=关闭；台架/调试固件置 1 */
#endif

#define PRT_CAN_DEBUG_ID            0x18FF5858UL

/* ============================================================
 * 1. L1 FOC 过流保护（foc_protect.c）
 * ============================================================ */
#define PRT_FOC_OC_FAST_PH_A           60.0f
#define PRT_FOC_OC_FAST_WIN_DEF     32u
#define PRT_FOC_OC_FAST_WIN_MIN     8u
#define PRT_FOC_OC_FAST_WIN_MAX     256u

#define PRT_FOC_OC_SLOW_PH_A           50.0f
#define PRT_FOC_OC_SLOW_WIN_DEF     256u
#define PRT_FOC_OC_SLOW_WIN_MIN     32u
#define PRT_FOC_OC_SLOW_WIN_MAX     1024u

#define PRT_FOC_OC_SLOW_CONFIRM_MS  500u
#define PRT_FOC_OC_RECOVER_PH_A        1.5f
#define PRT_FOC_OC_RECOVER_MS       200u
#define PRT_FOC_OC_LATCH_TRIPS      3u
#define PRT_FOC_OC_LATCH_RECOVER_MS 2000u
#define PRT_FOC_OC_BLANK_MS         150u

/* 运行期可调范围（t_protect / sys_config 校验用）
 * 2026-12-04：允许 0A，便于台架用低阈值模拟过流；
 *             0A 表示"任意非零相电流立即触发对应层"。 */
#define PRT_FOC_OC_FAST_PH_A_MIN       0.0f
#define PRT_FOC_OC_FAST_PH_A_MAX       100.0f
#define PRT_FOC_OC_SLOW_PH_A_MIN       0.0f
#define PRT_FOC_OC_SLOW_PH_A_MAX       100.0f

/* ============================================================
 * 2. L1 电机堵转保护（motor_stall.c）
 *    仅保留三档母线过流；低速 36rpm/2.5s 判据已移除。
 * ============================================================ */
#define PRT_FOC_STALL_OC3_BUS_A10       550u
#define PRT_FOC_STALL_OC3_MS        10u
#define PRT_FOC_STALL_OC2_BUS_A10       520u
#define PRT_FOC_STALL_OC2_MS        100u
#define PRT_FOC_STALL_OC1_BUS_A10       480u
#define PRT_FOC_STALL_OC1_MS        500u
#define PRT_FOC_STALL_MOTOR_RATED_BUS_A10 370u
#define PRT_FOC_STALL_AUTO_CLEAR_MS 0u
/* 故障自动清除：母线电流低于此值且 FOC 已回 IDLE */
#define PRT_FOC_STALL_CLEAR_BUS_A10 20u

/* ============================================================
 * 3. L1 环路限幅
 * ============================================================ */
/* 电流环 */
#define PRT_FOC_CL_VMAX_V           6.8f
#define PRT_FOC_CL_IREF_MAX_PH_A       50.0f
#define PRT_FOC_CL_ITERM_MAX_V      3.5f

/* 速度环 */
/* 【2026-12-05 用户裁定】2600 → 3000：电机本体上限 3000 rpm，钳位与之一致。
 * ⚠ 这里只是"首次建表默认值"；已烧过参数的设备必须
 *   `t_cfg set prot_spd_max_rpm 3000 save` + `reset` 才生效。 */
#define PRT_FOC_SPD_MAX_RPM         3000.0f
#define PRT_FOC_SPD_ACCEL_RPM_S     1000.0f
#define PRT_FOC_SPD_DECEL_RPM_S     1000.0f
#define PRT_FOC_SPD_IQ_LIMIT_PH_MA     37000.0f
#define PRT_FOC_SPD_ITERM_MAX_PH_MA    37000.0f

/* 位置环 */
#define PRT_FOC_POS_DEC_RPM_S       1000.0f
#define PRT_FOC_POS_KD_RPM_PER_RPM  0.0f
#define PRT_FOC_POS_VMAX_INIT_RPM   2500.0f
#define PRT_FOC_POS_IQ_LIMIT_PH_MA     50000.0f
#define PRT_FOC_POS_DB_REV          0.5f
#define PRT_FOC_POS_INPOS_RPM       10.0f
#define PRT_FOC_POS_ERR_MAX_REV     3.0f
#define PRT_FOC_POS_LIMIT_REV       1000000.0f

/* ============================================================
 * 4. L2 轴安全（swing_axis.c）
 * ============================================================ */
#define PRT_AXIS_LIMIT_L_X10        (-1010)
#define PRT_AXIS_LIMIT_R_X10        2160
#define PRT_AXIS_STEP_MIN_X10       10
#define PRT_AXIS_STEP_MAX_X10       100

#define PRT_AXIS_ZERO_REARM_X10     100
#define PRT_AXIS_ZERO_REARM_MARGIN_X10 50
#define PRT_AXIS_LEAD_MAX_X10       500
/* 手动 jog 超前量增益（2026-12-05）：lead = 刹车距离 × gain/100。
 * 100 = 1.0（旧行为）：包络刚好在饱和临界点，100 ms 刷新把长按速度拖到 ~2200；
 * 150 = 1.5：err 全程大于刹车距离，包络保持饱和，长按可跑到 vmax(2500)；
 *            松手停车距离按 dec 单独计算，不受本增益影响。 */
#define PRT_AXIS_LEAD_GAIN_X100     150

#define PRT_AXIS_TICK_MS            50u
#define PRT_AXIS_TARGET_DIV         2u
#define PRT_AXIS_STOP_TIMEOUT_MS    5000u
#define PRT_AXIS_JOG_WAIT_MS        15000u

#define PRT_AXIS_BRAKE_UNLOCK_MS    130u
#define PRT_AXIS_BRAKE_LOCK_MS      100u
#define PRT_AXIS_BRAKE_TIMEOUT_MS   500u

#define PRT_AXIS_JOG_LEAD_STEP_MS   300u
#define PRT_AXIS_JOG_LEAD_FULL_MS   800u

/* 轴层速度/力矩默认值 */
#define PRT_AXIS_VMAX_JOG           2700
#define PRT_AXIS_VMAX_ABS           2700

/* 手动 jog 两阶段：
 *   STEP：按下后 0~PRT_AXIS_JOG_LEAD_STEP_MS，目标固定 PRT_AXIS_STEP_X10
 *         这段时间不追目标，保证短按严格走一步
 *   CONT：超过分界仍按住，目标 = 当前角 ± 刹车距离，跑额定速度 */
#define PRT_AXIS_STEP_X10           10      /* 1.0° 单步 */
#define PRT_AXIS_ACCEL_JOG_STEP     500     /* STEP 阶段加速 rpm/s */
#define PRT_AXIS_ACCEL_JOG_CONT     1000    /* CONT 阶段加速 rpm/s */
#define PRT_AXIS_DEC_JOG            2500    /* 单步减速 rpm/s（需台架确认） */

/* 一键 / 绝对移动 */
#define PRT_AXIS_ACCEL_ABS          1000
#define PRT_AXIS_DEC_ABS            1000

/* 预测停车点余量：按当前速度算出的刹车距离再加 0.5°，
 * 避免停在目标前反复蠕行 */
#define PRT_AXIS_STOP_MARGIN_X10    5

/* 【2026-12-05】位置环 iq 限幅只有一处定义：PRT_FOC_POS_IQ_LIMIT_PH_MA（见上方）。
 * 原来这里还有一个同名同值的 PRT_AXIS_IQ_LIMIT_PH_MA，但全工程没有 .c 使用它，
 * 只被 PDEF_AXIS_IQ_LIMIT_MA 拿去做了显示默认值 —— 改它不会改变任何控制量，
 * 现场极易改错地方。已删除，PDEF_AXIS_IQ_LIMIT_MA 直接指向 FOC 那份。 */

/* ============================================================
 * 5. L3 业务策略
 * ============================================================ */
/* 欠压 */
#define PRT_UV_ENTER_MV             11000
#define PRT_UV_RECOVER_MV           11500
#define PRT_UV_CONFIRM_MS           30
#define PRT_UV_RECOVER_MS           500
#define PRT_UV_BLANK_MS             200

/* CAN 通信故障（comm_sta / 控制器灯） */
#define PRT_COMM_FAULT_MS           300

/* 整车启车/故障 */
#define PRT_VEH_ENTER_RPM           400
#define PRT_VEH_EXIT_RPM            350
/* 【2026-12-05 用户裁定】启车电压门限 13.0 → 12.0V。
 * 原 13.0V 实质是"发电机在转"的代理量：12V 电瓶静止 12.4~12.9V，
 * 发动机不着的整机永远停在 ACC_ON，电角度标定被整车前置挡死。
 * 判据仍是**严格大于** ⇒ 120 表示需 >12.0V（12.1V 起算）。
 * ⚠ 与 需求基线 §4.5 / Q-78「维持 13.0V」冲突，已在 业务.md 记录改判；
 *   需求基线正文待用户签署后同步。 */
#define PRT_VEH_ENTER_VOLT_DV       120
#define PRT_VEH_EXIT_VOLT_DV        125
#define PRT_VEH_ENTER_MS            500
#define PRT_VEH_EXIT_MS             1000
#define PRT_VEH_FAULT_MS            2000
#define PRT_VEH_CAN_SILENT_MS       500
#define PRT_ACC_ENTER_MS            500
#define PRT_ACC_EXIT_MS             500
#define PRT_ACC_POLL_MS             50

/* 举升限位/传感器 */
#define PRT_LIFT_UPPER_X10          550
#define PRT_LIFT_LOWER_X10          (-540)
#define PRT_LIFT_LIMIT_TOL_X10      20

#define PRT_LIFT_SENS_HI_ENTER_MV   4800
#define PRT_LIFT_SENS_HI_EXIT_MV    4400
#define PRT_LIFT_SENS_LO_ENTER_MV   250
#define PRT_LIFT_SENS_LO_EXIT_MV    520
#define PRT_LIFT_SENS_CONFIRM_MS    2000
#define PRT_LIFT_SENS_RECOVER_MS    2000
#define PRT_LIFT_HOLD_MS            5000

/* 回转角度/过零 */
#define PRT_SWING_LIMIT_L_X10       (-1010)
#define PRT_SWING_LIMIT_R_X10       2160
#define PRT_SWING_LIMIT_TOL_X10     20
#define PRT_SWING_ZERO_STOP         1

/* 校准状态机 */
#define PRT_CAL_PREP_MS             5000u
#define PRT_CAL_EXEC_TIMEOUT_MS     10000u
#define PRT_CAL_MAX_PER_BOOT        2u

#endif /* PROTECT_CFG_H */
