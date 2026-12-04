/**
 * @file    log_ts.h
 * @brief   RTT 控制台逐行时间戳（2026-11-24）
 *
 * 【做什么】
 *   在每一行 RTT 打印前面自动加 `[秒.微秒]`，例如：
 *       [    12.345678] [Seq] Step 0 complete
 *       [    12.401233] [Axis] stopped @1200 x10, brake lock
 *
 * 【时间源】
 *   - 毫秒：`rt_tick_get()`（RT_TICK_PER_SECOND = 1000）
 *   - 毫秒内细分：读 `SysTick->VAL`（200 MHz 计数，5 ns 分辨率）
 *   两者拼成 µs，**不占用任何硬件定时器、不加中断**。
 *
 * 【为什么钩在 RTT 驱动】
 *   本工程 `rt_console_set_device("jlinkRtt")` 之后，`rt_kprintf()` 走
 *   `rt_device_write()` → 串口驱动 `_rtt_putc()`，**不会**走弱函数
 *   `rt_hw_console_output()`。所以时间戳必须挂在 `_rtt_putc()` 上，
 *   由 `log_ts_before_char()` / `log_ts_after_char()` 维护"行首"状态。
 *
 * 【开关】
 *   L1 编译总闸：`LOG_TS_ENABLE`（本文件，默认 1）。
 *       置 0 = 时间戳代码不参与编译，`_rtt_putc()` 里也整段被裁掉，
 *       用于"发现 RTT 缓冲丢字符 / 嫌日志太长"时彻底关掉。
 *   L3 运行开关：`t_logts on|off|stat|reset`（纯 RAM，不落盘）。
 *
 * 【约束】
 *   - 格式化**不能**调用 `rt_kprintf`（会递归回 `_rtt_putc`）；
 *     本模块只用整型手工拼字符串，无浮点、无动态分配。
 *   - 只在每行第一个非换行字符前插入，行内不会重复。
 */

#ifndef __LOG_TS_H
#define __LOG_TS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 编译总闸：0 = 整层不编译（彻底消除时间戳开销与丢字符风险）
 * 也可在编译命令里 -DLOG_TS_ENABLE=0 覆盖
 * ============================================================ */
#ifndef LOG_TS_ENABLE
#define LOG_TS_ENABLE   1
#endif

/* HCLK / 1MHz。本板 HCLK = 200 MHz，故 1µs = 200 个 SysTick 计数。
 * 换主频时必须同步改这里，否则 µs 数字会成比例失真。 */
#define LOG_TS_CYCLES_PER_US    200U

#if LOG_TS_ENABLE

/**
 * @brief 初始化（复位行首状态与计数；由 INIT_BOARD_EXPORT 自动调用）
 * @return 0（INIT_EXPORT 要求 int(void) 原型）
 */
int log_ts_init(void);

/**
 * @brief 该字符写入前是否需要先写时间戳
 * @return 1 = 这是本行第一个非换行字符，应先写 `log_ts_prefix()`
 * @note  调用顺序必须是 before_char → 写前缀 → 写字符 → after_char
 */
uint8_t log_ts_before_char(char c);

/**
 * @brief 写字符之后更新行首状态（遇 '\n' 复位）
 */
void log_ts_after_char(char c);

/**
 * @brief 生成并返回时间戳前缀（静态缓冲区，`[   s.us] `）
 * @note  只在 log_ts_before_char() 返回 1 时调用
 */
const char *log_ts_prefix(void);

/**
 * @brief 运行期开关（1=开，0=关；关闭时不插入前缀）
 */
void    log_ts_enable(uint8_t en);
uint8_t log_ts_is_enabled(void);

/** 上电至今的微秒数（32 位，约 71 分钟回绕；仅诊断用） */
uint32_t log_ts_uptime_us(void);

/** 已输出的行数（用于判断有没有被时间戳拖慢/丢行） */
uint32_t log_ts_line_count(void);

/** 行计数清零（t_logts reset） */
void log_ts_reset_count(void);

#else   /* LOG_TS_ENABLE == 0：全部退化，调用点开销为 0 */

#define log_ts_init()           do { } while (0)
#define log_ts_before_char(c)   (0)
#define log_ts_after_char(c)    do { } while (0)
#define log_ts_prefix()         ""
#define log_ts_enable(en)       do { } while (0)
#define log_ts_is_enabled()     (0)
#define log_ts_uptime_us()      (0U)
#define log_ts_line_count()     (0U)
#define log_ts_reset_count()    do { } while (0)

#endif  /* LOG_TS_ENABLE */

#ifdef __cplusplus
}
#endif

#endif /* __LOG_TS_H */
