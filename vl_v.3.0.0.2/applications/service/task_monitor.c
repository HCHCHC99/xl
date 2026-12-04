/**
 * @file    task_monitor.c
 * @brief   精简任务监控实现
 *
 * 两个能力：
 *   1) 心跳饿死检测：周期任务每轮调用 task_monitor_beat()，超过各自超时未
 *      心跳就打印 [TM] STARVED。
 *   2) 栈水位：直接复用 stack_guard_scan()，不重复实现哨兵扫描。
 *
 * 注意：心跳只能说明“任务没跑到循环顶部”，不能直接说明“谁占 CPU”。
 *       tshell 没有周期心跳，只查其 TCB 是否长期 READY 却不运行。
 */
#include "task_monitor.h"
#include "stack_guard.h"

#include <rtthread.h>
#include <rthw.h>
#include <finsh.h>

typedef struct {
    const char *name;
    uint32_t    timeout_ms;     /* 0 = 不做心跳检测 */
    volatile uint32_t last_tick;
    volatile uint8_t  reported;
} task_beat_item_t;

static task_beat_item_t s_beat[TM_COUNT] = {
    { "ctrl_loop", 100U,  0U, 0U },
    { "app_main",  500U,  0U, 0U },
    { "can_tx",    1000U, 0U, 0U },
    { "can_parser", 0U,   0U, 0U },    /* 只查状态 */
    { "bg_sched",  2000U, 0U, 0U },
    { "tshell",    0U,    0U, 0U },   /* 只查状态 */
};

static struct rt_timer s_poll_timer;
static uint8_t  s_inited = 0U;
static uint8_t  s_tshell_ready_cnt = 0U;
static uint8_t  s_tshell_reported = 0U;

static uint32_t tm_ms_to_tick(uint32_t ms)
{
    return (uint32_t)rt_tick_from_millisecond((rt_int32_t)ms);
}

static int tm_thread_prio(const char *name)
{
    rt_thread_t t = rt_thread_find((char *)name);
    return (t != RT_NULL) ? (int)t->current_priority : -1;
}

static int tm_thread_stat(const char *name)
{
    rt_thread_t t = rt_thread_find((char *)name);
    return (t != RT_NULL) ? (int)(t->stat & RT_THREAD_STAT_MASK) : -1;
}

void task_monitor_poll(void)
{
    uint32_t now = (uint32_t)rt_tick_get();
    uint8_t  i;

    for (i = 0U; i < (uint8_t)TM_COUNT; i++) {
        uint32_t timeout_tick;
        uint32_t stale;

        if (s_beat[i].timeout_ms == 0U || s_beat[i].last_tick == 0U) {
            continue;
        }

        timeout_tick = tm_ms_to_tick(s_beat[i].timeout_ms);
        stale = now - s_beat[i].last_tick;
        if (stale > timeout_tick) {
            if (s_beat[i].reported == 0U) {
                s_beat[i].reported = 1U;
                rt_kprintf("=====================================\n");
                rt_kprintf("=====================================\n");
                rt_kprintf("=====================================\n");
                rt_kprintf("[TM] STARVED %s prio=%d stat=%d stale=%ums timeout=%ums\n",
                           s_beat[i].name,
                           tm_thread_prio(s_beat[i].name),
                           tm_thread_stat(s_beat[i].name),
                           (unsigned)(stale * 1000U / RT_TICK_PER_SECOND),
                           (unsigned)s_beat[i].timeout_ms);
                rt_kprintf("=====================================\n");
                rt_kprintf("=====================================\n");
                rt_kprintf("=====================================\n");

                /* 定时器线程优先级 4，高于 ctrl_loop/app_main，可在 shell
                 * 被饿死时仍打印一次全体状态快照，定位当前 RUNNING 的线程。 */
                task_monitor_dump();
            }
        } else {
            s_beat[i].reported = 0U;
        }
    }

    /* tshell 是事件驱动：不心跳，只查“READY 但连续 3 秒不运行” */
    {
        rt_thread_t t = rt_thread_find("tshell");
        if (t == RT_NULL) {
            if (s_tshell_reported == 0U) {
                s_tshell_reported = 1U;
                rt_kprintf("[TM] tshell not found\n");
            }
        } else if ((t->stat & RT_THREAD_STAT_MASK) == RT_THREAD_READY) {
            if (s_tshell_ready_cnt < 3U) {
                s_tshell_ready_cnt++;
            }
            if ((s_tshell_ready_cnt >= 3U) && (s_tshell_reported == 0U)) {
                s_tshell_reported = 1U;
                rt_kprintf("[TM] tshell READY but not running prio=%d\n",
                           (int)t->current_priority);
            }
        } else {
            s_tshell_ready_cnt = 0U;
            s_tshell_reported = 0U;
        }
    }

    /* 复用已有栈水位巡检（内部自带 1s 节流/启动延迟/告警次数限制） */
    stack_guard_scan();
}

static void task_monitor_timer_cb(void *parameter)
{
    (void)parameter;
    task_monitor_poll();
}

void task_monitor_init(void)
{
    uint8_t i;
    uint32_t now;

    if (s_inited != 0U) {
        return;
    }

    now = (uint32_t)rt_tick_get();
    for (i = 0U; i < (uint8_t)TM_COUNT; i++) {
        s_beat[i].last_tick = now;
        s_beat[i].reported  = 0U;
    }

    rt_timer_init(&s_poll_timer,
                  "taskmon",
                  task_monitor_timer_cb,
                  RT_NULL,
                  rt_tick_from_millisecond(1000),
                  RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);
    rt_timer_start(&s_poll_timer);
    s_inited = 1U;
}

void task_monitor_beat(task_mon_id_t id)
{
    if ((uint32_t)id < (uint32_t)TM_COUNT) {
        s_beat[id].last_tick = (uint32_t)rt_tick_get();
        s_beat[id].reported  = 0U;
    }
}

void task_monitor_dump(void)
{
    uint32_t now = (uint32_t)rt_tick_get();
    uint8_t  i;

    rt_kprintf("[TM] ===== task monitor =====\n");
    for (i = 0U; i < (uint8_t)TM_COUNT; i++) {
        rt_thread_t t = rt_thread_find((char *)s_beat[i].name);
        uint32_t age = (s_beat[i].last_tick != 0U) ? (now - s_beat[i].last_tick) : 0U;

        if (t != RT_NULL) {
            rt_kprintf("[TM] %-9s prio=%d stat=%d age=%ums timeout=%ums\n",
                       s_beat[i].name,
                       (int)t->current_priority,
                       (int)(t->stat & RT_THREAD_STAT_MASK),
                       (unsigned)(age * 1000U / RT_TICK_PER_SECOND),
                       (unsigned)s_beat[i].timeout_ms);
        } else {
            rt_kprintf("[TM] %-9s not found\n", s_beat[i].name);
        }
    }
    rt_kprintf("[TM] =========================\n");
}

static void cmd_t_tm(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    task_monitor_dump();
}
MSH_CMD_EXPORT_ALIAS(cmd_t_tm, t_tm, task monitor dump);
