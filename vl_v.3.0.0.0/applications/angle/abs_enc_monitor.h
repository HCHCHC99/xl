/**
 * @file    abs_enc_monitor.h
 * @brief   SPI 绝对编码器（KTH7812 ×3）在线监测/上电初值
 * @note    2026-11-25：ABZ 继续做 FOC 电角度；SPI 只做：
 *          1) 上电由 abs_enc_angle_start() 做 3×500 ms 采样（±0.1°）建立初值；
 *          2) 在线检测由 abs_enc_stop_poll() 在 IDLE 时进行，只看 dev1；
 *          3) abs_enc_monitor_start() / abs_enc_monitor_task_50ms() 两个接口
 *             已停用（调用点已注释），保留仅为历史。
 */

#ifndef __ABS_ENC_MONITOR_H__
#define __ABS_ENC_MONITOR_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 上电初值/在线状态 */
typedef struct {
    uint8_t  hw_ready;       /* SPI/KTH 驱动已初始化 */
    uint8_t  started;        /* 已执行上电初值采样 */
    uint8_t  init_valid;     /* 3 次 ±2 LSB 成功 */
    uint8_t  online;         /* 当前在线（3 次有效） */
    uint8_t  sim_mode;       /* 1 = 模拟模式：屏蔽 SPI 离线故障 */
    uint8_t  fail_cnt;       /* 连续无效次数 */
    uint8_t  ok_cnt;         /* 连续有效次数 */
    uint16_t raw[3];         /* 最近一次三颗 raw */
    int32_t  angle_x10;      /* 最近一次 abs_angle 解算角（0.1°） */
} abs_enc_monitor_t;

void abs_enc_monitor_hw_init(void);       /* bsp_hw_init：只初始化 SPI/KTH */
int  abs_enc_monitor_start(void);         /* 上电初值：3 次 ±2 LSB + 解算 */
void abs_enc_monitor_task_50ms(void);     /* 50 ms 在线检测 */
int  abs_enc_monitor_calibrate(void);     /* focmode 3 完成后校验 */
void abs_enc_monitor_get(abs_enc_monitor_t *out);
uint8_t abs_enc_monitor_is_online(void);
uint8_t abs_enc_monitor_init_valid(void);

/* 【测试】实时估算 dev1/ABZ 的传动比（×1000）。
 * 电机静止时保持上次值；SPI 无效时为 -1。 */
extern volatile int32_t g_spi_ratio_x1000;
/* 【2026-11-30】g_spi_pos1/2/3 已随 t_spi_pos 删除：50 ms 后台累计在
 * >600 rpm 会整圈混叠，ratio 不能作为 SPI 判据。 */
extern volatile uint16_t g_spi_raw1;
extern volatile uint16_t g_spi_raw2;
extern volatile uint16_t g_spi_raw3;
extern volatile int32_t  g_tube_abs_x10;
extern volatile uint8_t  g_tube_abs_valid;
extern volatile uint8_t g_abs_first_boot_req;   /* 1 = 首次自标定待办 */
int  app_abs_zero_tube(void);                   /* 当前解算值 -> 筒角 0°（落盘） */
int  abs_tube_rebaseline(void);                 /* 重存三颗基准，当前 = 筒角 0° */
void abs_tube_abs_set(int32_t tube_x10);
int32_t abs_tube_get_cnt(void);      /* 筒角在 dev1 计数域的值（1 count 精度） */
void abs_tube_abs_update(void);
void abs_enc_raw_update(void);
void abs_enc_ratio_update(void);

/* ABS_CAL: dev2 -> electrical angle, saved in slow sector 62 */
extern uint8_t g_abs_cal_valid;
extern uint8_t g_spi_fault;
void abs_enc_boot_init(void);
void abs_enc_angle_start(void);
void abs_enc_angle_poll(void);
void abs_enc_mode3_done(void);
void abs_enc_cal_poll(void);
void abs_enc_stop_poll(void);
void    abs_enc_monitor_set_sim(uint8_t on);

#ifdef __cplusplus
}
#endif

#endif /* __ABS_ENC_MONITOR_H__ */