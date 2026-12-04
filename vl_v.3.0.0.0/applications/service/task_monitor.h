/**
 * @file    task_monitor.h
 * @brief   精简任务监控：心跳饿死检测 + 复用 stack_guard 栈水位
 * @note    只依赖 RT-Thread；不替代 RT-Thread 的 list_thread/ps。
 */
#ifndef TASK_MONITOR_H
#define TASK_MONITOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    TM_CTRL_LOOP = 0,   /* 1 ms 控制环 */
    TM_APP_MAIN,        /* 50 ms tick 前台 */
    TM_CAN_TX,          /* CAN 周期发送线程 */
    TM_CAN_PARSER,      /* CAN 接收解析线程：只查状态 */
    TM_BG_SCHED,        /* 后台调度线程 */
    TM_TSHELL,          /* shell：不心跳，只查 READY 长期不运行 */
    TM_COUNT
} task_mon_id_t;

void task_monitor_init(void);
void task_monitor_beat(task_mon_id_t id);
void task_monitor_poll(void);       /* 1 s 周期调用 */
void task_monitor_dump(void);       /* msh: t_tm */

#ifdef __cplusplus
}
#endif

#endif /* TASK_MONITOR_H */