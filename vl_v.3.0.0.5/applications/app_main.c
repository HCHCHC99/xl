/**
 * @file    app_main.c
 * @brief   前台主线程：事件驱动，处理核心业务
 */

#include <rtthread.h>
#include "hc32_ll.h"
#include "app_event.h"
#include "sys_param/sys_param.h"
#include "lift/lift_adc.h"
#include "ipc_center.h"
#include "framework/state_engine/state_engine.h"

#include "lift/lift_angle.h"
#include "lift/lift_control.h"
#include "lift/lift_actions.h"
#include "lift/lift_sensor.h"

#include "swing/swing_angle.h"
#include "swing/swing_control.h"

#include "swing/swing_actions.h"
#include "mode/mode_control.h"
#include "mode/mode_actions.h"

/* CAN 状态上报发送帧缓存（事件驱动数据源） */
#include "CAN/status_tx.h"
#include "CAN/led_tx.h"
#include "CAN/ut_can_handlers.h"

/* 启车状态判定 */
#include "service/vehicle_state.h"

/* 钥匙上电状态（PB0，Q33 独立于启车判定） */
#include "service/key_state.h"

/* 序列引擎（需 seq_control_set_vehicle_started） */
#include "sequence/seq_control.h"

/* 零点校准状态机（P9 / B-10，选项 A） */
#include "calib/calib_ctrl.h"

/* 母线欠压监视（业务.md §13.6-A / 任务清单 §10.5）*/
#include "service/sys_voltage.h"

/* 【B3】台架模拟：举升角随阀输出爬升（仅 INPUT_SIM_ENABLE 时有效） */
#include "service/input_sim.h"
#include "service/task_monitor.h"

/* 欠压/下电急停：FOC 回 IDLE + 回转动作层停电机/锁止 + 抱闸 + 举升序列停止 */
#include "motor/foc/core/foc_run.h"
#include "hw/hw_brake.h"
#include "bsp/bsp_brake.h"              /* g_swing_brake */

/* 欠压快照：快区 payload（批次 1 已就绪）*/
#include "param/param_store.h"
#include "param/param_map.h"
#include "motor/foc/cfg_motor.h"        /* CFG_ENCODER_CPR / CFG_MOTOR_POLE_PAIRS */
#include "motor/drv/hw_encoder.h"       /* g_enc_elec_dir / g_enc_elec_offset */
#include "motor/foc/foc_control.h"      /* 20kHz 控制链诊断标志 */
#include "motor/foc/foc_protect.h"      /* Foc_Protect_LogPoll：Trip 日志延后打印 */
#include "motor/foc/core/foc_run.h"

/* 无公共头的两个统计接口 */
extern rt_uint32_t rtt_console_drop_take(rt_uint32_t *events);
extern rt_uint32_t rt_hw_can_get_rx_overrun_count(void);
extern rt_uint32_t rtt_console_downfull_take(void);
#include "motor/foc/encoder_calib.h"    /* g_motor_is_aligned */

#include <string.h>                     /* memset */

#include "framework/state_engine/sm_assert.h"

/* ============================================================
 * 【2026-11-26】app_main 50 ms tick DWT 耗时
 * ------------------------------------------------------------
 * 每 1 s 打印一次：
 *   [APP] max tick=...us avg=...us count=...
 * 用于确认 50 ms tick 是否真的吃掉了大量 CPU。
 * 诊断后把 APP_TICK_DWT_TRACE 改 0。
 * ============================================================ */
#define APP_TICK_DWT_TRACE  0

#if APP_TICK_DWT_TRACE
/* 50 ms tick 内分阶段最大值 */
#define APP_STAGE_TRACE     1
#if APP_STAGE_TRACE
typedef enum {
    APP_ST_SIM = 0,
    APP_ST_LIFT_UPDATE,
    APP_ST_SWING_UPDATE,
    APP_ST_SWING_ACT,
    APP_ST_LIFT_ACT,
    APP_ST_MODE,
    APP_ST_STATUS_TX,
    APP_ST_LED_TX,
    APP_ST_LIFT_FAULT,
    APP_ST_VEHICLE,
    APP_ST_ACC,
    APP_ST_VALVE_FB,
    APP_ST_LIFT_MOVE,
    APP_ST_ARB,
    APP_ST_SEQ,
    APP_ST_CALIB,
    APP_ST_COUNT
} app_stage_id_t;

static const char *const s_app_stage_name[APP_ST_COUNT] = {
    "sim", "lift_upd", "swing_upd", "swing_act", "lift_act", "mode",
    "status_tx", "led_tx", "lift_fault", "vehicle", "acc", "valve_fb",
    "lift_move", "arb", "seq", "calib"
};
static uint32_t s_app_stage_max[APP_ST_COUNT];

static void app_stage_note(app_stage_id_t id, uint32_t cyc)
{
    if ((uint32_t)id < (uint32_t)APP_ST_COUNT) {
        if (cyc > s_app_stage_max[id]) {
            s_app_stage_max[id] = cyc;
        }
    }
}
#endif /* APP_STAGE_TRACE */

#define APP_TIME(id, expr) \
    do { \
        uint32_t _app_t = DWT->CYCCNT; \
        expr; \
        app_stage_note((id), DWT->CYCCNT - _app_t); \
    } while (0)

static uint32_t s_app_tick_max_cyc;
static uint32_t s_app_tick_sum_cyc;
static uint32_t s_app_tick_count;
static uint32_t s_app_tick_report;

static uint32_t app_cyc_to_us(uint32_t cyc)
{
    uint32_t per_us = SystemCoreClock / 1000000U;
    return (per_us != 0U) ? (cyc / per_us) : 0U;
}

static void app_tick_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_app_tick_report = (uint32_t)rt_tick_get();
}

static void app_stage_report(void)
{
    uint8_t i;
    uint32_t dominant = 0U;

    for (i = 0U; i < (uint8_t)APP_ST_COUNT; i++) {
        uint32_t us = app_cyc_to_us(s_app_stage_max[i]);
        if (us > dominant) {
            dominant = us;
        }
        if (us >= 100U) {
            rt_kprintf("[APP] st %-9s=%luus\n",
                       s_app_stage_name[i], (unsigned long)us);
        }
    }
    if (dominant == 0U) {
        rt_kprintf("[APP] st: no single stage >100us (preemption?)\n");
    }
    for (i = 0U; i < (uint8_t)APP_ST_COUNT; i++) {
        s_app_stage_max[i] = 0U;
    }
}

static void app_tick_note(uint32_t cyc)
{
    uint32_t now = (uint32_t)rt_tick_get();

    if (cyc > s_app_tick_max_cyc) {
        s_app_tick_max_cyc = cyc;
    }
    s_app_tick_sum_cyc += cyc;
    s_app_tick_count++;

    if ((uint32_t)(now - s_app_tick_report) < 1000U) {
        return;
    }
    s_app_tick_report = now;

    rt_kprintf("[APP] max tick=%luus avg=%luus count=%lu\n",
               (unsigned long)app_cyc_to_us(s_app_tick_max_cyc),
               (unsigned long)((s_app_tick_count != 0U)
                                   ? app_cyc_to_us(s_app_tick_sum_cyc / s_app_tick_count)
                                   : 0U),
               (unsigned long)s_app_tick_count);

    app_stage_report();

    s_app_tick_max_cyc = 0U;
    s_app_tick_sum_cyc = 0U;
    s_app_tick_count   = 0U;
}
#else  /* APP_TICK_DWT_TRACE == 0：保留调用点，去掉计时与打印 */
#define APP_TIME(id, expr)   do { expr; } while (0)
#endif /* APP_TICK_DWT_TRACE */

/* 2026-11-15 C2：描述表路由 + 能力门禁（LEG-3 / G-07 / Q-C4） */
#include "framework/core/obj_desc.h"
#include "framework/manager/ctrl_manager.h"
#include "mode/sys_caps.h"

/* 2026-11-23 P1：仲裁影子骨架（只记录，不拦截） */
#include "arbiter/arbiter.h"

/* 2026-11-23 P2：一键序列周期推进 + 一键事件分发 */
#include "sequence/seq_control.h"

/* 2026-11-25：SPI 绝对编码器在线检测 */
#include "angle/abs_enc_monitor.h"

/* 全局管理器实例：沿用工程惯例在各使用点 extern（见 boot_table.c / lift_init.c） */
extern ctrl_manager_t g_ctrl_mgr;

/* ============================================================
 * 启车门禁判定
 * ============================================================
 * 依据 SRS：
 *   REQ003/004/005/006（手动左/右/上/下）→ 前置条件仅为「车辆上电」
 *   REQ007/008/009（一键右中/右后/回位）→ 前置条件为「车辆处于启车状态」
 *   REQ011/012（离合结合/分离）        → 前置条件为「车辆处于启车状态」
 *
 * 因此只能按事件枚举精确拦截，不能按区间：
 *   SWING_EVT_ONKEY_* 与 SWING_EVT_LEFT/RIGHT_* 同在 0x2000 区间。
 * ============================================================ */
static uint8_t evt_needs_vehicle_started(app_event_t e)
{
    switch (e) {
    case SWING_EVT_ONKEY_MIDDLE:
    case SWING_EVT_ONKEY_REAR:
    case SWING_EVT_ONKEY_HOME:
        return 1U;

    case SEQ_EVT_ONKEY_MIDDLE:
    case SEQ_EVT_ONKEY_REAR:
    case SEQ_EVT_ONKEY_HOME:
        return 1U;

    case CLUTCH_EVT_COMBINE:
    case CLUTCH_EVT_SEPARATE:
        return 1U;

    default:
        return 0U;      /* 手动上下/左右：只需上电，放行 */
    }
}

/* ============================================================
 * 门 1 门禁判定（Q-C / D-P1，2026-11-14 随 P2 补）
 * ============================================================
 * 依据：需求基线 §3.3 REQ-PWR-03「acc_is_on()==0 时所有动作指令（含手动四向）被拒绝」
 *       + §4.5 Q-C「去抖窗口内动作放行，确认下电后禁动作」。
 *
 * 【Q-C 怎么成立】钥匙下电去抖由 key_state 模块负责：500ms 窗口内
 *   acc_is_on() 仍返回 1 ⇒ 本门禁不拦 ⇒ 动作放行（TEMP-E5 临时偏差）；
 *   去抖确认后才返回 0 ⇒ 拦下动作指令。无需在门禁里另做计时。
 *
 * ⚠️ 安全铁律：**限制启动，绝不能限制停止**。
 *    本函数只列「按下 / 触发」类事件；松开、限位、故障、序列内部推进
 *    一律返回 0 放行，否则钥匙一掉电，正在动的筒会停不下来。
 * ============================================================ */
static uint8_t evt_is_motion_start(app_event_t e)
{
    switch (e) {
    /* 手动四向：只拦「按下」，松开必须放行 */
    case LIFT_EVT_UP_DOWN:
    case LIFT_EVT_DOWN_DOWN:
    case SWING_EVT_LEFT_DOWN:
    case SWING_EVT_RIGHT_DOWN:

    /* 一键（SWING 与 SEQ 两套枚举） */
    case SWING_EVT_ONKEY_MIDDLE:
    case SWING_EVT_ONKEY_REAR:
    case SWING_EVT_ONKEY_HOME:
    case SEQ_EVT_ONKEY_MIDDLE:
    case SEQ_EVT_ONKEY_REAR:
    case SEQ_EVT_ONKEY_HOME:

    /* 离合 */
    case CLUTCH_EVT_COMBINE:
    case CLUTCH_EVT_SEPARATE:
        return 1U;

    default:
        return 0U;   /* 松开 / 限位 / 故障 / 序列内部推进 / 系统事件：放行 */
    }
}

/* 外部举升角对象 */
extern lift_angle_t g_lift_angle;
//extern StateMachine_t g_lift_sm;

/* ============================================================
 * 急停（任务清单 §10.5-B）
 * ------------------------------------------------------------
 * 回转侧：FOC 回 IDLE（全低 + 抱闸）后复用动作层停电机/锁止；
 * 举升侧：投 LIFT_EVT_SEQ_STOP → 状态机迁移回 IDLE，exit 里关阀。
 * 欠压进入与 ACC 下电共用本函数；**本函数不存档**（存档见 UV 分支）。
 * ============================================================ */
static void app_emergency_stop(void)
{
    /* 1. 回转：FOC 回 IDLE（全低 + 抱闸），再复用动作层停电机/锁止 */
    Foc_Run_SetMode(FOC_RUN_IDLE);
    swing_act_enter_locking(&g_swing_obj.ctx);
    hw_brake_lock(&g_swing_brake);

    /* 2. 举升：投 SEQ_STOP → 状态机回 IDLE，exit 里关阀（表中已有该迁移行）*/
    control_object_process(&g_lift_obj.base, LIFT_EVT_SEQ_STOP);
}

/* ============================================================
 * 欠压快照（任务清单 §10.5-D）
 * ------------------------------------------------------------
 * fast payload 现只含 {rec_magic, snapshot_seq}；CPR / 极对数 / offset / dir /
 * valid / 筒角 / 指纹等字段已迁到 abs_cal 记录。snapshot_seq 仍在此处自增。
 * 落盘用 param_fast_save_now()：它是"更新 RAM + 立即同步写一条"，
 * 不能再叠加 param_fast_save()（异步请求会多写一条、多占一个槽位，
 * 掉电瞬间可能因此触发扇区擦除）。
 * ============================================================ */
static void uv_snapshot_save(void)
{
    param_fast_payload_t p;

    if (param_fast_load(&p) != 0) {
        memset(&p, 0, sizeof(p));
        p.rec_magic = PARAM_FAST_REC_MAGIC;
    }
    p.rec_magic = PARAM_FAST_REC_MAGIC;
    p.snapshot_seq++;
    (void)param_fast_save_now(&p);
    rt_kprintf("[UV] snapshot saved: seq=%lu\n",
               (unsigned long)p.snapshot_seq);
}

void app_main_thread_entry(void *param)
{
    app_event_t event;

    rt_kprintf("[app_main] Started, waiting for events...\n\n");

    /* 欠压监视已在 sys_voltage_init() 启动 10 ms 轮询；
     * 此处只打印生效参数（首次定时器回调已完成 CFG_ID_UV_* 读取）。 */
    sys_voltage_monitor_start();

    /* 【P9 / B-10】校准状态机（不进 boot 表：纯 RAM 状态，无需在启动期占一步） */
    calib_ctrl_init();

    /* 精简任务监控：心跳 + 复用 stack_guard 栈水位
     * 临时关闭任务监控（心跳/栈水位）：取消下一行注释即恢复；
     * 关掉后 task_monitor_beat() 全部失效，不只是不打日志。 */
    /* task_monitor_init(); */

#if APP_TICK_DWT_TRACE
    app_tick_dwt_init();
#endif

    while (1) {
        /* 首次进入前台线程时，用 dev2 恢复电角度 */
        {
            static uint8_t s_abs_boot_done = 0U;
            if (s_abs_boot_done == 0U) {
                s_abs_boot_done = 1U;
                abs_enc_boot_init();
            }
        }
        /* 阻塞等待事件（无事件时挂起）
         * 【P1 / 2026-11-23】改走 app_event_wait()：停止类待处理环优先，
         * 环空才阻塞等主队列。已入队事件的取出顺序不变。 */
        event = app_event_wait();

        /* ----- 50ms Tick 处理 ----- */
        if (event == EVT_TICK_50MS) {
            task_monitor_beat(TM_APP_MAIN);

            /* 统一故障位打印：ISR 只置位，这里补 RTT */
            Protect_LogPoll();
            /* P4：t_protect 改过保护参数后，FOC 回 IDLE 时自动落盘 */
            Protect_AutoSavePoll();

#if TEST_BENCH_MODE >= TEST_BENCH_MODE_AUTO
            /* 台架模式：上电自动满足台架前置（acc/母线/转速/举升/对齐/置零）。
             * 不阻塞启动，内部是 50ms 步进状态机；约 4~5 s 完成。
             * 打开方式：input_sim.h 里 TEST_BENCH_MODE（PROD/AUTO/DYNO）。 */
            test_bench_auto_tick();
#endif

            /* 【测试】实时估算 dev1/ABZ 传动比，VOFA ch10 观察 */
            abs_enc_raw_update();
            abs_enc_ratio_update();
            abs_enc_cal_poll();
            if (Foc_Run_GetMode() == FOC_RUN_IDLE) {
                abs_enc_stop_poll();
            }
            abs_enc_angle_poll();

            /* 1s 消费一次 20kHz 控制链诊断标志 */
            {
                static uint8_t s_foc_diag_div = 0U;

                if (++s_foc_diag_div >= 20U) {
                    s_foc_diag_div = 0U;
                    foc_diag_report();
                }
            }
#if APP_TICK_DWT_TRACE
            uint32_t app_tick_t0 = DWT->CYCCNT;
#endif
            /* 【B3】台架模拟：举升阀通电时按速率爬升模拟举升角。
             * 必须在 lift_angle_update() 之前，本拍就能读到新角度。 */
            APP_TIME(APP_ST_SIM, input_sim_lift_ramp_tick());

            /* 更新举升角对象：读取电压 → 计算角度 → 检测位置变化 → 投递事件 */
            APP_TIME(APP_ST_LIFT_UPDATE, lift_angle_update(&g_lift_angle));

            /* 更新回转角对象：读 ABZ 增量 → 算筒角 → 检测位置变化 → 投递事件；
             * 三颗 SPI 读数由上面的 abs_enc_raw_update() 负责 */
            //abs_enc_monitor_task_50ms();
            APP_TIME(APP_ST_SWING_UPDATE, swing_angle_update(&g_swing_angle));
            abs_tube_abs_update();

            /* 【2026-12-03】系统级告警汇总（每 1 s 一次，50ms × 20）
             * 统一放在普通线程打印，避免在 timer 线程 / ISR 里调 kprintf：
             *   ① OC 跳闸日志（Foc_Protect_Trip 只置标志）
             *   ② RTT 上行丢字节（主机不读时 NO_BLOCK_SKIP 会静默丢）
             *   ③ CAN 接收溢出（硬件 FIFO 满丢帧） */
            {
                static uint8_t s_syswarn_div = 0U;

                if (++s_syswarn_div >= 20U) {
                    rt_uint32_t ev = 0U;
                    rt_uint32_t n;

                    s_syswarn_div = 0U;

                    Foc_Protect_LogPoll();

                    n = rtt_console_drop_take(&ev);
                    if (n != 0U) {
                        rt_kprintf("[RTT] DROP %lu bytes / %lu msgs (host not reading)\r\n",
                                   (unsigned long)n, (unsigned long)ev);
                    }

                    n = rt_hw_can_get_rx_overrun_count();
                    if (n != 0U) {
                        rt_kprintf("[CAN] RX OVERRUN: %lu frames lost (FIFO full)\r\n",
                                   (unsigned long)n);
                    }

                    /* 【2026-12-04】RTT 下行（主机→目标）缓冲顶满次数：
                     * 出现即说明主机写入被丢弃，msh 可能收到残缺命令。 */
                    n = rtt_console_downfull_take();
                    if (n != 0U) {
                        rt_kprintf("[RTT] DOWN FULL: %lu times (command input may be lost)\r\n",
                                   (unsigned long)n);
                    }
                }
            }

            /* 【2026-12-02】首次自标定：SPI 解算成功、三颗基准已存、tube_off=0 之后，
             * 把举升当前电压也定为 0° 并置"已标定"。只在首次（Flash 空白）执行一次。 */
            if (g_abs_first_boot_req != 0U) {
                uint16_t mv = lift_adc_read_mv(RT_NULL);

                g_abs_first_boot_req = 0U;
                if ((mv >= LIFT_ADC_SIG_MIN_MV) && (mv <= LIFT_ADC_SIG_MAX_MV)) {
                    sys_param_set_lift_zero_voltage(mv);
                    sys_param_set_calibrated(1U);
                    rt_kprintf("[SELFCAL] first boot: tube=0.0deg, lift=0 (%umV), saved\n",
                               (unsigned)mv);
                } else {
                    rt_kprintf("[SELFCAL] skip lift zero: %umV outside [%u,%u]\n",
                               (unsigned)mv,
                               (unsigned)LIFT_ADC_SIG_MIN_MV,
                               (unsigned)LIFT_ADC_SIG_MAX_MV);
                }
            }

            /* 2. 刹车到位上报
                                       *    必须显式调用：StateFuncTable_t 只有 state/enter/exit 三个字段
                                       *    （state_engine.h:46-50），没有 tick 回调入口 */
            APP_TIME(APP_ST_SWING_ACT, swing_act_tick_check(&g_swing_obj.ctx));
            APP_TIME(APP_ST_LIFT_ACT, lift_act_tick_check(&g_lift_obj.ctx));
            /* 3. 模式超时检测（同样无法挂进函数表） */
            APP_TIME(APP_ST_MODE, mode_tick_check(&g_mode_obj.ctx));

            /* 4. 角度已刷新 → 状态帧 / 灯帧全量重算（P8 / 2026-11-23）
             *    直接调 refresh，不投事件：
             *    - 事件队列多一次往返，且描述表若漏映射就静默失效
             *      （旧实现 9 个字段里 6 个永远停在初值，就是这个坑）；
             *    - 灯色要跟随阀输出/状态机变化，不能只等 LED 类事件。 */
            APP_TIME(APP_ST_STATUS_TX, status_tx_refresh());
            APP_TIME(APP_ST_LED_TX, led_tx_refresh());

            /* 5. 角度传感器故障 → 举升控制上下文
             *    感知层不依赖业务层，由调度层在此搬运 */
            if (g_lift_angle.sensor != RT_NULL) {
#if APP_TICK_DWT_TRACE
                uint32_t _app_t = DWT->CYCCNT;
#endif
                lift_control_update_sensor_fault(
                    lift_sensor_get_fault(g_lift_angle.sensor));
#if APP_TICK_DWT_TRACE
                app_stage_note(APP_ST_LIFT_FAULT, DWT->CYCCNT - _app_t);
#endif
            }

            /* 6. 启车状态判定：50ms 轮询 + 迟滞 */
            APP_TIME(APP_ST_VEHICLE, vehicle_poll());

            /* 7. 钥匙上电状态：PB0 低有效 + 500ms 去抖
             *    【Q33 独立】与启车判定无耦合，各自独立维护状态 */
            APP_TIME(APP_ST_ACC, acc_poll());

            /* 阀故障 500ms 去抖（P4 / B-5）
             *   收到 0x18FF0E63 只登记原始码，这里推进计时；满 500ms 才确认。
             *   必须放在 seq_control_update() 之前：同一拍内先确认故障、再判中断，
             *   否则序列会多跑一步。 */
            APP_TIME(APP_ST_VALVE_FB, lift_control_valve_fb_poll());

            /* 【B2 / 2026-11-24】举升目标角监督：到点关阀 / 超时 / 故障中止。
             * 放在 seq_control_update() 之前，让"到位关阀"与序列判条件同一拍收口。 */
            APP_TIME(APP_ST_LIFT_MOVE, lift_control_move_poll());

//            if (++s_tick_div >= 4U) {             /* 200ms 状态帧 */
//                s_tick_div = 0U;
//                valve_tx_apply();
//            }

            /* 【P2 / 2026-11-23】仲裁 owner 释放：模块回到 IDLE 后让出 owner，
             * 否则 P3 开 enforce 会误判"某人占用中"把人锁死。只释放、不抢占。 */
            APP_TIME(APP_ST_ARB, arb_owner_sync());

            /* 【P2 / 2026-11-23】序列引擎周期推进。
             * 原实现本行被注释，且上面提前 continue 使本段不可达，
             * 导致一键即使触发也永远停在第一步。必须放在 continue 之前。 */
            APP_TIME(APP_ST_SEQ, seq_control_update());

            /* 【P9 / B-10】校准状态机周期推进：PREP 5s 窗口、EXEC 轮询
             * Foc_Proc_IsBusy()、DONE/FAIL 2s 回 IDLE。 */
            APP_TIME(APP_ST_CALIB, calib_ctrl_tick_50ms());

#if APP_TICK_DWT_TRACE
            app_tick_note(DWT->CYCCNT - app_tick_t0);
#endif
            continue;   /* tick 不投给状态机：自转移在 state_engine.c:106 直接 return，投了也是空转 */
        }

        /* ----- 校准事件（P9 / B-10）：0x3000 区间转发给校准状态机 -----
         * 键盘的 CALIB_EVT_CLICK / DOUBLE_CLICK / LONG_PRESS / KEY_UP 都从
         * 这里进 calib_ctrl_feed()。灯色由 50ms tick 的 led_tx_refresh()
         * 全量重算，不需要在这里再投 LED 事件。 */
        if ((event >= CALIB_EVENT_BASE) && (event < 0x4000U)) {
            calib_ctrl_feed(event);
            continue;
        }

        /* ----- 系统事件：启车 / 熄车状态跳变 ----- */
        if (event == SYS_EVT_VEHICLE_STARTED) {
            /* 【F4 修复 2026-11-12】原代码只 post_event 未同步序列引擎，
             * 导致 seq_control.c:43 的 ctx->vehicle_started 恒 0
             * ⇒ 一键序列即使被唤醒也被拒（门禁读 vehicle_is_started() 另一个变量）。 */
            seq_control_set_vehicle_started(1U);
            rt_kprintf("[app_main] vehicle STARTED -> output enabled\n");
            post_event(CAN_EVT_LED_IND);        /* 通知灯帧刷新 */
            continue;
        }
        if (event == SYS_EVT_VEHICLE_STOPPED) {
            /* 【2026-11-14 P2 / D-4】整车对象已不再发此事件（REQ-PWR-06）。
             * 本分支保留仅为兼容，正常路径的序列清除已移到 SYS_EVT_ACC_OFF。 */
            seq_control_set_vehicle_started(0U);    /* 【F4 修复 2026-11-12】同步熄车 */
            rt_kprintf("[app_main] vehicle STOPPED -> output disabled\n");
            post_event(CAN_EVT_LED_IND);
            continue;
        }

        /* ----- 系统事件：钥匙上电 / 下电（Q33 独立状态） -----
         * 【2026-11-14 P2 / Q-C】下电确认后：① 序列侧清启车副本
         * ② 门 1 门禁统一在下方 evt_is_motion_start() 拦截动作指令。
         * 【D-4 / REQ-PWR-06】整车对象不再发 SYS_EVT_VEHICLE_STOPPED，
         * 因此原来由该事件承担的 seq_control_set_vehicle_started(0)
         * 必须移到这里，否则钥匙下电后序列引擎仍误以为已启车。 */
        if (event == SYS_EVT_ACC_ON) {
            rt_kprintf("[app_main] ignition key ON\n");
            post_event(CAN_EVT_LED_IND);
            continue;
        }
        if (event == SYS_EVT_ACC_OFF) {
            rt_kprintf("[app_main] ignition key OFF -> gate1 closed, seq cleared\n");
            /* 【§10.5-B】下电急停：回转停 + 抱闸 + 举升阀关；**不存档**
             * （欠压才存档；下电时电压余量不确定，不冒写 Flash 的风险）*/
            (void)Protect_SetBit(PRT_F_ACC_OFF_STOP);
            app_emergency_stop();
            seq_control_abort(SEQ_ABORT_PRECOND_LOST);   /* A2：立即收口序列 */
            seq_control_set_vehicle_started(0U);   /* D-4：替代 STOPPED 事件的清除职责 */
            post_event(CAN_EVT_LED_IND);
            continue;
        }

        /* ----- 系统事件：母线欠压进入 → 急停 + 存档 + 上报（§10.5-B） ----- */
        if (event == SYS_EVT_UV_ENTER) {
            rt_kprintf("[app_main] UV enter: bus=%lumV -> emergency stop\n",
                       (unsigned long)sys_voltage_read_bus_mv());
            (void)Protect_SetBit(PRT_F_UV_EMERGENCY);
            app_emergency_stop();
            seq_control_abort(SEQ_ABORT_PRECOND_LOST);   /* A2：欠压立即收口序列 */
            rt_thread_mdelay(20);           /* 等编码器 count 稳定 */
            uv_snapshot_save();             /* §10.5-D：写快区并同步落盘 */
            post_event(CAN_EVT_STA_POWER);  /* 状态帧上报欠压 */
            continue;
        }

        /* ----- 系统事件：母线欠压恢复（迟滞回正常） ----- */
        if (event == SYS_EVT_UV_RECOVER) {
            rt_kprintf("[app_main] UV recover: bus=%lumV -> normal\n",
                       (unsigned long)sys_voltage_read_bus_mv());
            post_event(CAN_EVT_STA_POWER);  /* 状态帧恢复 00 */
            continue;
        }

        /* ----- 系统事件：机型设置被清除（Q4 可配置行为） ----- */
        if (event == SYS_EVT_TEETH_CLEARED) {
            /* 由 sys_param.teeth_clear_action 触发（TEETH_CLEAR_STOP）
             * TODO(Q4)：按业务需要停止输出
             *   post_event(SWING_EVT_SEQ_ABORT);
             *   post_event(LIFT_EVT_SEQ_STOP);
             *   或调用对应模块 stop 接口 */
            rt_kprintf("[app_main] teeth cleared -> stop output\n");
            continue;
        }

        /* ----- CAN 状态上报事件（0x4010 ~ 0x402F）-----
         * 只刷新本机发送帧的本地缓存，实际发帧由 can_tx 周期调度。
         * 区间与 app_event.h can_event_t 定义保持一致。
         */
        if (event >= (CAN_EVENT_BASE + 0x10) && event <= (CAN_EVENT_BASE + 0x2F)) {
            status_tx_on_event(event);
            led_tx_on_event(event);
            continue;
        }

        /* ----- 门 1 门禁（Q-C / D-P1）：钥匙下电确认后禁止一切动作指令 -----
         * 放在启车门禁之前；停止类事件已在 evt_is_motion_start() 中排除。
         * FAULT 态下车门 1 仍成立 ⇒ 手动四向放行、一键由下方门 2 拒绝
         * ⇒ 自然实现 Q-B ①「仅手动」。 */
        if ((acc_is_on() == 0U) && (evt_is_motion_start(event) != 0U)) {
            rt_kprintf("[app_main] drop evt 0x%X: ACC off (gate 1)\n",
                       (unsigned)event);
            continue;
        }

        /* ----- 启车门禁：一键/离合需启车状态，手动四向放行（SRS） ----- */
        if ((vehicle_is_started() == 0U) &&
            (evt_needs_vehicle_started(event) != 0U)) {
            rt_kprintf("[app_main] drop evt 0x%X: vehicle not started\n",
                       (unsigned)event);
            continue;
        }

        /* ----- 仲裁影子探针（P1 / 2026-11-23）-----
         * 位置：两道门禁之后、描述表路由之前。
         * 影子模式只记录决策，不改变下方任何路由分支；下方每条终止路径
         * 都必须调用 arb_shadow_actual() 完成对账。 */
        arb_shadow_probe(event);

        /* ----- 事件路由（2026-11-15 C2 / LEG-3 / G-07）-----
         * 【Q-C4 按建议代裁定】先查描述表；命中后做能力门禁，再经
         * control_object_process() 专用投递接口（E-2）同步触发引擎一次。
         * 【引擎非周期调度 E-1】只有匹配到事件才查表/投递，不在此轮询。
         * 【零回归】未命中描述表的事件仍走下方原有区间分支：mode（②类）
         * 保持原路径；本段未命中的只剩 0x5000/0x6000 仍静默丢弃
         * （0x3000 与 0x7000 已各有路由，见上）
         * （I-04，属 Q-C7 范围外，本批不改）。
         * 【门禁粒度】required_caps 是对象级粗粒度（MANUAL）；一键/校准
         * 等事件级能力仍由动作层 sys_mode_allows_* 判定，待 S2 落地后细化。 */
        {
            const ctrl_obj_desc_t *desc = obj_desc_find_by_event(event);

            if (desc != NULL) {
                control_object_t *target =
                    ctrl_manager_find_by_type(&g_ctrl_mgr,
                                              (ctrl_obj_type_t)desc->type);

                if ((sys_caps_get() & desc->required_caps) != desc->required_caps) {
                    rt_kprintf("[app_main] drop evt 0x%X: caps=0x%X need=0x%X\n",
                               (unsigned)event, (unsigned)sys_caps_get(),
                               (unsigned)desc->required_caps);
                    arb_shadow_actual(0U);
                } else if (target == NULL) {
                    rt_kprintf("[app_main] drop evt 0x%X: type=%u not registered\n",
                               (unsigned)event, (unsigned)desc->type);
                    arb_shadow_actual(0U);
                } else {
                    /* E-2：唯一入口，基类校验 base.sm / is_initialized 后投一次 */
                    control_object_process(target, event);

                    /* 【P2 / 2026-11-23】序列对象的状态机只有 IDLE/ACTIVE 两态
                     * （SEQ_OBJ_EVT_START/FINISH/ABORT），一键按键本身不引起
                     * 状态迁移 ⇒ 投递后补一次"命令分发"。只有 SEQ 类需要。 */
                    if (desc->type == CTRL_OBJ_TYPE_SEQ) {
                        seq_control_on_event(event);
                    }
                    arb_shadow_actual(1U);
                }
                continue;   /* 描述表已命中，不再走下面的旧区间分支 */
            }
        }

        /* ----- 回退：未命中描述表时的原有区间路由（保持既有行为） -----
         * 【Q-F6 / 2026-11-14 E1 铁律 2 整改】原来 3 处直接调
         * StateMachine_SendEvent(&xxx.sm_instance, ...)，绕过 control_object
         * 聚合根。现统一改走**专用投递接口** control_object_process()
         * （= obj_base_process，obj_base.c:106），由基类校验
         * base.sm / is_initialized 后再同步触发引擎一次。 */
        if (event >= LIFT_EVENT_BASE && event < SWING_EVENT_BASE) {
            /* 举升 0x1000 ~ 0x1FFF */
            control_object_process(&g_lift_obj.base, event);
            arb_shadow_actual(1U);
        } else if (event >= SWING_EVENT_BASE && event < CALIB_EVENT_BASE) {
            /* 回转 0x2000 ~ 0x2FFF（原先遗漏，导致左右手动完全不动） */
            control_object_process(&g_swing_obj.base, event);
            arb_shadow_actual(1U);
        } else if (event >= MODE_EVENT_BASE && event <= (MODE_EVENT_BASE + 0x0FF)) {
            /* 【P0 修正 2026-10-27】模式事件 0x8000 ~ 0x80FF 原先无人接收。
             * mode_init() → mode_control_set_mode() → control_object_emit()
             *   实际是投递到 g_app_event_mq（ctrl_executor.c:24-33 single_emit），
             * 但 app_main 只路由 0x1000/0x2000 两个区间，模式事件被静默丢弃。
             * 现转发给模式状态机，使 MODE_EVT_ENTER_* 能真正驱动迁移。 */
            control_object_process(&g_mode_obj.base, event);
            arb_shadow_actual(1U);
        } else {
            /* 0x3000 校准已在函数开头转发给 calib_ctrl_feed()；0x7000 序列走
             * 描述表转 seq_control_on_event。本段只剩 0x5000 离合 / 0x6000 OTA
             * 尚无路由：影子据此把"判 GRANT 却没人接"记成 mismatch_link，
             * 作为后续阶段补齐路由的依据。 */
            arb_shadow_actual(0U);
        }
        /* 校准 0x3000：已在函数开头转发给 calib_ctrl_feed()，此处不再处理 */

    }
}
