/**
 * @file    log_ts.c
 * @brief   RTT 控制台逐行时间戳实现（2026-11-24）
 */

#include "log_ts.h"

#if LOG_TS_ENABLE

#include "hc32_ll.h"
#include <rtthread.h>
#include <finsh.h>
#include <string.h>

/* ============================================================
 * 内部状态
 * ============================================================ */
static uint8_t  s_en            = 1U;   /* 运行开关 */
static uint8_t  s_at_line_start = 1U;   /* 1 = 下一个非换行字符是本行首 */
static uint32_t s_lines         = 0U;   /* 已输出行数（诊断） */
static char     s_pfx[20];              /* 时间戳前缀缓冲 */

/* ============================================================
 * 整型手工格式化（不用 %f / 不调用 rt_kprintf，避免递归）
 * ============================================================ */
static uint32_t put_u32(char *p, uint32_t v, uint32_t width, char pad)
{
    char     tmp[10];
    uint32_t n = 0U;
    uint32_t i;

    do {
        tmp[n++] = (char)('0' + (char)(v % 10U));
        v /= 10U;
    } while ((v != 0U) && (n < sizeof(tmp)));

    while (n < width) {
        tmp[n++] = pad;
    }
    for (i = 0U; i < n; i++) {
        p[i] = tmp[n - 1U - i];
    }
    return n;
}

/* ============================================================
 * 时间基：tick(ms) + SysTick 细分(µs)
 * ============================================================ */
static uint32_t ts_us_in_current_ms(void)
{
    uint32_t load;
    uint32_t val;
    uint32_t elapsed;

    load = SysTick->LOAD + 1U;          /* CMSIS 存的是 reload-1 */
    if (load <= 1U) {
        return 0U;                      /* SysTick 还没配置（极早期） */
    }
    val = SysTick->VAL & 0x00FFFFFFU;
    if (val > load) {
        return 0U;                      /* 防御：异常读数 */
    }
    elapsed = load - val;
    return elapsed / LOG_TS_CYCLES_PER_US;
}

uint32_t log_ts_uptime_us(void)
{
    uint32_t t1 = rt_tick_get();
    uint32_t us = ts_us_in_current_ms();
    uint32_t t2 = rt_tick_get();

    if (t1 != t2) {                     /* 跨过 tick 边界：重取一次，避免差 1 ms */
        t1 = t2;
        us = ts_us_in_current_ms();
    }
    if (us > 999U) {
        us = 999U;
    }
    return (t1 * 1000U) + us;
}

const char *log_ts_prefix(void)
{
    uint32_t t1;
    uint32_t t2;
    uint32_t us;
    uint32_t sec;
    uint32_t frac;
    uint32_t n = 0U;

    t1 = rt_tick_get();
    us = ts_us_in_current_ms();
    t2 = rt_tick_get();
    if (t1 != t2) {
        t1 = t2;
        us = ts_us_in_current_ms();
    }
    if (us > 999U) {
        us = 999U;
    }

    sec  = t1 / 1000U;
    frac = ((t1 % 1000U) * 1000U) + us;

    s_pfx[n++] = '[';
    n += put_u32(&s_pfx[n], sec,  6U, ' ');
    s_pfx[n++] = '.';
    n += put_u32(&s_pfx[n], frac, 6U, '0');
    s_pfx[n++] = ']';
    s_pfx[n++] = ' ';
    s_pfx[n] = '\0';

    return s_pfx;
}

/* ============================================================
 * 行首状态机（由 RTT 驱动的 _rtt_putc 每字符调用）
 * ============================================================ */
uint8_t log_ts_before_char(char c)
{
    if (s_en == 0U) {
        return 0U;
    }
    if ((c == '\n') || (c == '\r')) {
        return 0U;
    }
    if (s_at_line_start != 0U) {
        s_at_line_start = 0U;
        return 1U;
    }
    return 0U;
}

void log_ts_after_char(char c)
{
    if (c == '\n') {
        s_at_line_start = 1U;
        s_lines++;
    }
}

/* ============================================================
 * 开关 / 诊断
 * ============================================================ */
void log_ts_enable(uint8_t en)
{
    s_en = (en != 0U) ? 1U : 0U;
    s_at_line_start = 1U;               /* 重新开启时从下一行开始加 */
}

uint8_t log_ts_is_enabled(void)
{
    return s_en;
}

uint32_t log_ts_line_count(void)
{
    return s_lines;
}

void log_ts_reset_count(void)
{
    s_lines = 0U;
}

int log_ts_init(void)
{
    s_en            = 1U;
    s_at_line_start = 1U;
    s_lines         = 0U;
    return 0;
}
INIT_BOARD_EXPORT(log_ts_init);

/* ============================================================
 * t_logts —— 现场开关与诊断
 *   t_logts            看状态
 *   t_logts on|off     运行期开关（纯 RAM）
 *   t_logts reset      行计数清零
 * ============================================================ */
static void t_logts(int argc, char **argv)
{
    if (argc >= 2) {
        if (strcmp(argv[1], "on") == 0) {
            log_ts_enable(1U);
            rt_kprintf("[LOGTS] on\n");
            return;
        }
        if (strcmp(argv[1], "off") == 0) {
            log_ts_enable(0U);
            rt_kprintf("[LOGTS] off\n");
            return;
        }
        if (strcmp(argv[1], "reset") == 0) {
            log_ts_reset_count();
            rt_kprintf("[LOGTS] lines reset\n");
            return;
        }
        rt_kprintf("[LOGTS] usage: t_logts [on|off|reset]\n");
        return;
    }

    {
        uint32_t us = log_ts_uptime_us();

        rt_kprintf("[LOGTS] en=%u macro=%u uptime=%lu.%06lu s lines=%lu\n",
                   (unsigned)log_ts_is_enabled(),
                   (unsigned)LOG_TS_ENABLE,
                   (unsigned long)(us / 1000000U),
                   (unsigned long)(us % 1000000U),
                   (unsigned long)log_ts_line_count());
    }
}
MSH_CMD_EXPORT_ALIAS(t_logts, t_logts, RTT log timestamp: [on|off|reset|stat]);

#endif /* LOG_TS_ENABLE */