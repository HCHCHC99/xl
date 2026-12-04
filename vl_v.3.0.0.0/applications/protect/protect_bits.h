/**
 *******************************************************************************
 * @file  protect_bits.h
 * @brief 保护故障位定义 + 统一停机原语声明（P2）
 *
 *        设计口径（业务.md §15.19 / 优化.md §5）：
 *          - 只记录“真正导致停机”的触发源，不记录起动被拒；
 *          - bit 一旦置位为 sticky，只有 Protect_ClearBits() 或重新上电才清；
 *          - 停机动作立即执行；RTT 打印由 Protect_LogPoll() 在 50ms 内补打。
 *
 *        RTT 约束：只使用 ASCII 与整型，不打印中文/浮点。
 *******************************************************************************
 */

#ifndef PROTECT_BITS_H
#define PROTECT_BITS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- L1：FOC / 电机 ---- */
#define PRT_F_OC_FAST           (1UL << 0)   /* FOC 相电流快层过流 */
#define PRT_F_OC_SLOW           (1UL << 1)   /* FOC 相电流慢层过流 */
#define PRT_F_STALL_OC          (1UL << 2)   /* 堵转-母线电流三档 */
#define PRT_F_STALL_LOW_RPM     (1UL << 3)   /* 已废弃：低速判据移除，保留位 */
#define PRT_F_CAL_OC            (1UL << 4)   /* 校准/一次性流程中过流 */

/* ---- L2：轴安全 ---- */
#define PRT_F_LIMIT_LEFT        (1UL << 8)   /* 左软限位停机 */
#define PRT_F_LIMIT_RIGHT       (1UL << 9)   /* 右软限位停机 */
#define PRT_F_ZERO_STOP         (1UL << 10)  /* 过零截停 */
#define PRT_F_STOP_TIMEOUT      (1UL << 11)  /* 停止超时强制锁闸 */
#define PRT_F_BRAKE_FAULT       (1UL << 12)  /* 抱闸故障 */
#define PRT_F_ENCODER_FAULT     (1UL << 13)  /* 编码器故障停机 */
#define PRT_F_FOC_MODE_LOST     (1UL << 14)  /* 位置环中 FOC 模式丢失 */

/* ---- L3：业务 ---- */
#define PRT_F_UV_EMERGENCY      (1UL << 16)  /* 欠压急停 */
#define PRT_F_COMM_FAULT        (1UL << 17)  /* CAN 通信故障 */
#define PRT_F_VEHICLE_FAULT     (1UL << 18)  /* 整车故障 */
#define PRT_F_VALVE_FAULT_UP    (1UL << 19)  /* 上升阀故障 */
#define PRT_F_VALVE_FAULT_DOWN  (1UL << 20)  /* 下降阀故障 */
#define PRT_F_LIFT_SENSOR_FAULT (1UL << 21)  /* 举升传感器故障 */
#define PRT_F_LIFT_LIMIT_UPPER  (1UL << 22)  /* 举升上限 */
#define PRT_F_LIFT_LIMIT_LOWER  (1UL << 23)  /* 举升下限 */
#define PRT_F_SEQ_TIMEOUT       (1UL << 24)  /* 序列超时 */
#define PRT_F_SEQ_ABORT_FAULT   (1UL << 25)  /* 序列故障中止 */
#define PRT_F_SEQ_ABORT_MANUAL  (1UL << 26)  /* 序列手动中止 */
#define PRT_F_ACC_OFF_STOP      (1UL << 27)  /* 钥匙下电停机 */
#define PRT_F_OTHER             (1UL << 31)  /* 其他/保留 */

/* ============================================================
 * API
 * ============================================================ */
/* 立即停机：SafeStop + 急停抱闸 + set bit；ISR 安全（IDLE 延迟到 1ms 任务） */
void     Protect_EmergencyStop(uint32_t fault_mask, int32_t detail);

/* 只置位：返回 1 = 本次新置位（用于判断是否重复打印） */
uint8_t  Protect_SetBit(uint32_t fault_mask);

/* 清位：同时允许下一次重新打印 */
void     Protect_ClearBits(uint32_t fault_mask);

uint32_t Protect_GetBits(void);
uint8_t  Protect_GetLastFault(void);
uint8_t  Protect_GetStopCount(void);      /* 累计停机次数（饱和到 255） */
const char *Protect_BitName(uint8_t bit); /* 故障位短名（RTT/诊断） */

/* 50ms 由 app_main 调用：打印新置位 */
void     Protect_LogPoll(void);

/* P4：t_protect 改 RAM 后，等安全态（FOC IDLE + 无流程 + 轴 IDLE）自动落盘 */
void     Protect_AutoSavePoll(void);

#ifdef __cplusplus
}
#endif

#endif /* PROTECT_BITS_H */
