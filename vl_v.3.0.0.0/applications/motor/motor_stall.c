/**
 * @file    motor_stall.c
 * @brief   电机堵转保护实现（电流三档 + 低速判据，OR 逻辑）
 *
 * 设计与取舍详见 motor_stall.h 的文件头注释。
 *
 * ============================================================
 * 【本文件的三条硬约束】
 * ------------------------------------------------------------
 * ① stall_on_current() 可能在 **20kHz 中断上下文**被调用
 *    ⇒ 函数体内禁止：除法 / 取模 / rt_kprintf / 任何锁 / 任何等待
 *    ⇒ 只用比较、自增、清零，最坏路径约 20 个周期
 *
 * ② 全整数运算，禁浮点（Q-63 float 豁免未批准）
 *    ⇒ 时间→样本数、转速比较全部用整数
 *
 * ③ 配置读不到必须 fail-safe 到默认值
 *    ⇒ 保护功能宁可用保守默认值，也不能因为配置表坏了就失效
 *
 * ============================================================
 * 【20kHz 计数器的溢出核查】
 * ------------------------------------------------------------
 * 最大计数 45A 档 = 500ms × 20 = 10000，uint16 上限 65535 ⇒ 安全。
 * 若将来把 oc1_ms 调到 > 3200ms，会溢出。stall_load_cfg() 内部
 * 做了钳位保护（见 STALL_MAX_MS），不会真的溢出。
 * ============================================================
 */

#include "motor_stall.h"

/* 【2026-11-10 彩标 P0】堵转阈值装载：正常=INFO，不单调=WARN */
#include "../log/log_color.h"

#include "drv/bsp_adc_foc.h"        /* foc_adc_get_bus_current_a10 */
#include "../config/sys_config.h"
#include "../hw/hw_brake.h"
#include "foc/core/foc_output.h"    /* Foc_Output_SafeStop */
#include "foc/core/foc_run.h"       /* Foc_Run_SetMode / Foc_Run_GetMode */

#include <string.h>

/* ============================================================
 * 外部依赖（避免头文件循环包含，此处前向声明）
 * ============================================================ */
extern hw_brake_t g_swing_brake;

/* 内部辅助的前向声明（定义在文件末尾） */
uint16_t motor_stall_get_last_current(void);

/* 计数器上限保护：65535 / STALL_SAMPLE_PER_MS。
 * 20kHz 下 = 3276ms，再留 76ms 余量取 3200ms。
 * 10kHz 下自动变成 6477ms，仍保证 uint16 不溢出。 */
#define STALL_MAX_CNT               (65535U)
#define STALL_MAX_MS                ((STALL_MAX_CNT / STALL_SAMPLE_PER_MS) - 76U)

/* ============================================================
 * 模块状态
 * ============================================================ */
static motor_stall_cfg_t s_cfg;
static motor_stall_ctx_t s_ctx;
static motor_t          *s_motor   = RT_NULL;
static uint8_t           s_inited  = 0U;
static volatile uint8_t  s_foc_idle_pending = 0U;  /* ISR 置位，5ms 任务补 Foc_Run_SetMode(IDLE) */

/* ============================================================
 * 内部：读一项配置，失败返回默认值
 * ------------------------------------------------------------
 * sys_config_get_i32() 返回 0 表示读到有效值；非 0 表示该 ID 不存在
 * 或类型不符。无论哪种，都必须回退到默认值 —— 这是"保护功能
 * 不能依赖配置表健康"的落地。
 * ============================================================ */
static uint16_t stall_read_u16(uint16_t id, uint16_t def)
{
    int32_t v = 0;

    if (sys_config_get_i32(id, &v) != 0)
    {
        return def;
    }
    if (v < 0)
    {
        return def;                 /* 负数对 uint16 无意义 */
    }
    if (v > 65535)
    {
        return def;
    }
    return (uint16_t)v;
}

/* 毫秒 → 20kHz 样本数，带溢出钳位 */
static uint16_t stall_ms_to_cnt(uint16_t ms)
{
    uint32_t cnt;

    if (ms > STALL_MAX_MS)
    {
        ms = STALL_MAX_MS;
    }
    cnt = (uint32_t)ms * STALL_SAMPLE_PER_MS;
    if (cnt > STALL_MAX_CNT)
    {
        cnt = STALL_MAX_CNT;
    }
    return (uint16_t)cnt;
}

/* ============================================================
 * 装载配置
 * ============================================================ */
void stall_load_cfg(void)
{
    s_cfg.oc3_a10 = stall_read_u16(CFG_ID_STALL_OC3_A10,     STALL_DEF_OC3_A10);
    s_cfg.oc3_ms  = stall_read_u16(CFG_ID_STALL_OC3_MS,      STALL_DEF_OC3_MS);
    s_cfg.oc2_a10 = stall_read_u16(CFG_ID_STALL_OC2_A10,     STALL_DEF_OC2_A10);
    s_cfg.oc2_ms  = stall_read_u16(CFG_ID_STALL_OC2_MS,      STALL_DEF_OC2_MS);
    s_cfg.oc1_a10 = stall_read_u16(CFG_ID_STALL_OC1_A10,     STALL_DEF_OC1_A10);
    s_cfg.oc1_ms  = stall_read_u16(CFG_ID_STALL_OC1_MS,      STALL_DEF_OC1_MS);
    s_cfg.rated_a10  = stall_read_u16(CFG_ID_MOTOR_RATED_A10,  STALL_DEF_MOTOR_RATED_A10);
    s_cfg.auto_clear_ms = stall_read_u16(CFG_ID_STALL_AUTO_CLEAR_MS,
                                         STALL_DEF_AUTO_CLEAR_MS);

    /* ---- 派生量：ms → 20kHz 样本数 ---- */
    s_cfg.oc3_cnt_max = stall_ms_to_cnt(s_cfg.oc3_ms);
    s_cfg.oc2_cnt_max = stall_ms_to_cnt(s_cfg.oc2_ms);
    s_cfg.oc1_cnt_max = stall_ms_to_cnt(s_cfg.oc1_ms);

    /* ---- 派生量：a10 → raw 域偏离量 ----
     * 只在装载时算一次，ISR 里直接用，零除法。 */
    s_cfg.oc3_dev_raw    = STALL_A10_TO_DEV_RAW(s_cfg.oc3_a10);
    s_cfg.oc2_dev_raw    = STALL_A10_TO_DEV_RAW(s_cfg.oc2_a10);
    s_cfg.oc1_dev_raw    = STALL_A10_TO_DEV_RAW(s_cfg.oc1_a10);
    s_cfg.clear_dev_raw  = STALL_A10_TO_DEV_RAW(STALL_DEF_CLEAR_BUS_A10);

    /* ---- 一致性检查：三档阈值必须递减 ----
     * 若用户把 oc3 < oc2 < oc1 配反了，会导致高档永不触发。
     * 这里不强行改值（那是改用户配置），只做一次告警。
     * 告警只在 init 时打，避免热更新时刷屏。 */
}

/* ============================================================
 * 触发
 * ------------------------------------------------------------
 * 动作序列（顺序不能乱）：
 *   1. 置 faulted 与 cause（先置位，防止重入时重复停机）
 *   2. Foc_Output_SafeStop() —— 全低 + PWM EMB
 *   3. hw_brake_emergency_lock() —— 抱闸（防溜车）
 *   4. 置 s_foc_idle_pending，5ms 任务补 Foc_Run_SetMode(IDLE)
 *   5. 记录快照与时间
 *
 * 为什么先置 faulted：stall_on_current 是 20kHz 调用，
 * 若先停机再置位，停机过程中的残余采样点可能再次进来重复执行。
 * ============================================================ */
static void stall_trigger(uint8_t cause)
{
    if (s_ctx.faulted)
    {
        return;                     /* 已故障，不重复停机 */
    }

    /* 快照必须在停机前取，停机后电流/转速会立刻掉下来 */
    s_ctx.snap_current_a10 = motor_stall_get_last_current();
    s_ctx.snap_tick        = rt_tick_get();

    s_ctx.faulted = 1U;
    s_ctx.cause   = cause;
    s_ctx.trigger_count++;
    s_ctx.last_trigger_tick = s_ctx.snap_tick;
    s_ctx.clear_wait_tick   = 0U;

    /* 1. 立即关桥：SafeStop = 全低 + PWM EMB（ISR 安全） */
    Foc_Output_SafeStop();

    /* 2. 紧急抱闸 */
    (void)hw_brake_emergency_lock(&g_swing_brake);

    /* 3. FOC_RUN_IDLE 不能进 20kHz ISR（内含打印/停环），
     *    置 pending 由 5ms 任务补。 */
    s_foc_idle_pending = 1U;

    /* 4. 兼容旧 motor_t 状态，供诊断读取 */
    if (s_motor != RT_NULL)
    {
        s_motor->state = MOTOR_STATE_FAULT;
    }
}

/* ============================================================
 * 20kHz 电流采样（raw 域，ISR 安全）
 * ------------------------------------------------------------
 * 三档独立计数，任一达到即触发。
 * "持续"语义：任一样本低于该档阈值 ⇒ 该档计数清零。
 *
 * 【为什么入参是 dev_raw 而不是 a10】
 *   本函数由 20kHz 中断调用。若入参用 0.1A，调用方每帧都要做一次
 *   int64 除法（foc_adc_raw_to_a10 内部），约 60~100 周期，
 *   20kHz 下白白吃掉 1.6% CPU 并拉长 ISR。
 *   改传 raw 域偏离量后，本函数内只剩整数比较，零除法。
 *   调用方用 foc_adc_get_bus_current_dev_raw() 取值（也是零除法）。
 *
 * 【为什么三档都要判，而不是只判最低档】
 *   最低档（45A/500ms）时间窗最长，但若电流瞬间冲到 55A，
 *   等 500ms 才停机就烧管了。必须三档并行，快档兜住冲击、
 *   慢档兜住缓慢升温。
 *
 * 【性能】最坏路径 3 次比较 + 3 次自增 + 1 次自增，约 20 周期。
 * ============================================================ */
void stall_on_current(uint16_t i_bus_dev_raw)
{
    uint8_t cause = STALL_CAUSE_NONE;

    if ((s_inited == 0U) || (s_ctx.faulted != 0U))
    {
        return;
    }

    /* ============================================================
     * 【2026-11-09】入参回到无符号
     * ------------------------------------------------------------
     * 母线电流物理上不反向，所以"偏离零点的量"天然非负，
     * foc_adc_get_bus_current_dev_raw() 已保证 raw <= zero 时返回 0。
     * 此处无需再取绝对值。
     *
     * 需要符号的是 IV/IW/IU（相/线电流），它们在 foc_adc_read()
     * 里保持 int16，与本函数无关。
     * ============================================================ */

    /* ---- 第 3 档：55A / 10ms ---- */
    if (i_bus_dev_raw >= s_cfg.oc3_dev_raw)
    {
        if (s_ctx.oc3_cnt < s_cfg.oc3_cnt_max)
        {
            s_ctx.oc3_cnt++;
        }
        if (s_ctx.oc3_cnt >= s_cfg.oc3_cnt_max)
        {
            cause |= STALL_CAUSE_OC3;
        }
    }
    else
    {
        s_ctx.oc3_cnt = 0U;
    }

    /* ---- 第 2 档：50A / 100ms ---- */
    if (i_bus_dev_raw >= s_cfg.oc2_dev_raw)
    {
        if (s_ctx.oc2_cnt < s_cfg.oc2_cnt_max)
        {
            s_ctx.oc2_cnt++;
        }
        if (s_ctx.oc2_cnt >= s_cfg.oc2_cnt_max)
        {
            cause |= STALL_CAUSE_OC2;
        }
    }
    else
    {
        s_ctx.oc2_cnt = 0U;
    }

    /* ---- 第 1 档：45A / 500ms ---- */
    if (i_bus_dev_raw >= s_cfg.oc1_dev_raw)
    {
        if (s_ctx.oc1_cnt < s_cfg.oc1_cnt_max)
        {
            s_ctx.oc1_cnt++;
        }
        if (s_ctx.oc1_cnt >= s_cfg.oc1_cnt_max)
        {
            cause |= STALL_CAUSE_OC1;
        }
    }
    else
    {
        s_ctx.oc1_cnt = 0U;
    }

    if (cause != STALL_CAUSE_NONE)
    {
        stall_trigger(cause);       /* 冷路径：仅在真触发时进入 */
    }
}

/* ============================================================
 * 5ms 周期任务
 * ------------------------------------------------------------
 * ① 补 FOC_RUN_IDLE（ISR 里只置 pending）
 * ② 故障自动清除：母线电流 < 2A 且 FOC 已回 IDLE
 *
 * 低速 36rpm/2.5s 判据已移除（方案 A，2026-12-04）。
 * ============================================================ */
void stall_on_tick(void)
{
    uint16_t i_mag;

    if (s_inited == 0U)
    {
        return;
    }

    /* ISR 里只做了 SafeStop + 抱闸；IDLE 在这里补，避免在 20kHz 里打印/停环 */
    if (s_foc_idle_pending != 0U)
    {
        s_foc_idle_pending = 0U;
        Foc_Run_SetMode(FOC_RUN_IDLE);
    }

    if (s_ctx.faulted == 0U)
    {
        return;
    }

    i_mag = foc_adc_get_bus_current_dev_raw();

    /* 清除条件：电流已降下来 且 FOC 已回 IDLE。
     * auto_clear_ms = 0（默认）表示条件满足立即清；> 0 则延时清。 */
    if ((i_mag < s_cfg.clear_dev_raw) &&
        (Foc_Run_GetMode() == FOC_RUN_IDLE))
    {
        if (s_cfg.auto_clear_ms == 0U)
        {
            motor_stall_clear();
        }
        else if (s_ctx.clear_wait_tick == 0U)
        {
            s_ctx.clear_wait_tick = rt_tick_get();
        }
        else if ((rt_tick_get() - s_ctx.clear_wait_tick) >=
                 (uint32_t)((s_cfg.auto_clear_ms + STALL_TICK_MS - 1U) /
                            STALL_TICK_MS))
        {
            motor_stall_clear();
        }
    }
    else
    {
        /* 电流还在或 FOC 未停，说明仍堵着/未收口，撤销清除等待 */
        s_ctx.clear_wait_tick = 0U;
    }
}

/* ============================================================
 * 初始化
 * ============================================================ */
int motor_stall_init(void *motor)
{
    if (s_inited != 0U)
    {
        s_motor = (motor_t *)motor;  /* 允许后来补挂 motor */
        return 0;
    }

    memset(&s_cfg, 0, sizeof(s_cfg));
    memset(&s_ctx, 0, sizeof(s_ctx));

    s_motor = (motor_t *)motor;
    stall_load_cfg();

    s_inited = 1U;

    LOG_INFO("[STALL] init: oc3=%u.%uA/%ums oc2=%u.%uA/%ums "
               "oc1=%u.%uA/%ums\n",
               (unsigned)(s_cfg.oc3_a10 / 10U), (unsigned)(s_cfg.oc3_a10 % 10U),
               (unsigned)s_cfg.oc3_ms,
               (unsigned)(s_cfg.oc2_a10 / 10U), (unsigned)(s_cfg.oc2_a10 % 10U),
               (unsigned)s_cfg.oc2_ms,
               (unsigned)(s_cfg.oc1_a10 / 10U), (unsigned)(s_cfg.oc1_a10 % 10U),
               (unsigned)s_cfg.oc1_ms);
    LOG_INFO("[STALL] init: low-speed criterion DISABLED; "
               "clear=%u.%uA bus + FOC IDLE, auto_clear=%ums\n",
               (unsigned)(STALL_DEF_CLEAR_BUS_A10 / 10U),
               (unsigned)(STALL_DEF_CLEAR_BUS_A10 % 10U),
               (unsigned)s_cfg.auto_clear_ms);

    /* 阈值单调性检查：高档阈值必须 >= 低档，否则高档永远先满足没意义 */
    if ((s_cfg.oc3_a10 < s_cfg.oc2_a10) || (s_cfg.oc2_a10 < s_cfg.oc1_a10))
    {
        LOG_WARN("[STALL] WARN: thresholds not monotonic "
                   "(oc3=%u oc2=%u oc1=%u), expect oc3>=oc2>=oc1\n",
                   (unsigned)s_cfg.oc3_a10,
                   (unsigned)s_cfg.oc2_a10,
                   (unsigned)s_cfg.oc1_a10);
    }

    return 0;
}

/* ============================================================
 * 查询与清除
 * ============================================================ */
uint8_t motor_stall_is_faulted(void)
{
    return s_ctx.faulted;
}

uint8_t motor_stall_get_cause(void)
{
    return s_ctx.cause;
}

const motor_stall_ctx_t *motor_stall_get_ctx(void)
{
    return &s_ctx;
}

void motor_stall_clear(void)
{
    /* 保留统计量（trigger_count / last_trigger_tick / 快照），
     * 只清"当前故障"与所有工作计数器 —— 便于事后追溯。 */
    s_ctx.faulted      = 0U;
    s_ctx.cause        = STALL_CAUSE_NONE;
    s_ctx.clear_wait_tick = 0U;

    s_ctx.oc3_cnt = 0U;
    s_ctx.oc2_cnt = 0U;
    s_ctx.oc1_cnt = 0U;

    /* 电机状态从 FAULT 恢复到 IDLE，允许再次按键执行。
     * 为什么要在这里做：需求是"松开手柄后故障清除，再次按下键则按
     * 按键动作执行"。若只清本模块的 faulted 而不改 motor->state，
     * 上层看到 FAULT 会拒绝启动。 */
    if (s_motor != RT_NULL)
    {
        if (s_motor->state == MOTOR_STATE_FAULT)
        {
            s_motor->state = MOTOR_STATE_IDLE;
            s_motor->fault = 0U;
        }
    }
}

/* ============================================================
 * 供 t_stall 与内部快照使用
 * ------------------------------------------------------------
 * 单独抽一个 getter 而不直接在 stall_trigger 里调 foc_adc_*，
 * 是为了让"快照"这件事只有一个实现点。
 *
 * 【2026-11-09】返回**有符号**：触发快照保留电流方向，
 * 便于事后分析是电动堵转（正）还是发电/回馈（负）。
 * ============================================================ */
uint16_t motor_stall_get_last_current(void)
{
    return foc_adc_get_bus_current_a10();
}

/* ============================================================
 * 供 boot 层使用的电机对象 getter
 * ------------------------------------------------------------
 * 为什么需要它而不是让 boot_table.c 直接 extern g_swing_motor：
 *   boot_table.c 刻意不 include motor.h（启动表层对业务类型零依赖），
 *   直接 extern 会引入 motor_t 的完整定义。
 *   本文件已经 include motor.h，在这里转一道最自然。
 * ============================================================ */
void *boot_get_swing_motor(void)
{
    extern motor_t g_swing_motor;

    return (void *)&g_swing_motor;
}