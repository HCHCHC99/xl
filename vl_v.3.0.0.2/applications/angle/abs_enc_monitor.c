/**
 * @file    abs_enc_monitor.c
 * @brief   SPI 绝对编码器（KTH7812 ×3）在线监测/上电初值
 */

#include "abs_enc_monitor.h"
#include "abs_angle.h"
#include "mech_cfg_store.h"   /* g_mech */
#include "../bsp_drv_spi.h"
#include "../bsp_dev_kth7812.h"
#include "../motor/drv/hw_encoder.h"
#include "../motor/foc/cfg_motor.h"
#include "../sys_param/sys_param.h"
#include "../param/param_store.h"
#include "../motor/foc/encoder_calib.h"
#include "../motor/foc/foc_position_loop.h"   /* g_pos_target_rev / g_pos_in_pos */
#include "../motor/foc/core/foc_run.h"
#include "../config/dir_config.h"   /* CFG_FOC_POS_SIGN */
#include "../swing/swing_angle.h"
#include "../swing/swing_axis.h"

/* ============================================================
 * 【2026-12-02 临时测试】齿比实测（t_ratio_ref / t_ratio）
 * 验证完把这里改 0 即可整块消失；或直接删掉带 TEMP-RATIO 标记的段落。
 * ============================================================ */
#define ABS_RATIO_TEST_ENABLE   1

/* 方向配置（避免引入 swing_control.h 的 motor.h 枚举冲突） */
extern uint8_t g_swing_dir_polarity;

#include <rtthread.h>
#include <finsh.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

#define ABS_ENC_FAIL_LIMIT   3U
#define ABS_ENC_OK_LIMIT     3U
#define ABS_ENC_INIT_TOL     2

static abs_enc_monitor_t s_mon;
static uint8_t s_saved_calibrated;

/* 【测试】dev1/ABZ 实时传动比，供 VOFA ch10 观察 */
volatile int32_t g_spi_ratio_x1000 = 0;

static uint16_t s_ratio_last_dev2;
static int32_t  s_ratio_last_abz;
static uint8_t  s_ratio_have;

/* 【2026-11-30 删除 t_spi_pos】原 g_spi_pos1/2/3 是 50 ms 后台累加量，
 * 单次增量被 ratio_wrap_diff 钳在 ±2048，转速 >600 rpm 就整圈丢失，
 * 不能作为 SPI 传动比的判据。改由"两次停机读 raw + ABZ 计数做锚"来测，
 * 见 t_ang_probe / t_spiabs / t_abz 的组合用法。 */
volatile uint16_t g_spi_raw1 = KTH7812_ANGLE_INVALID;
volatile uint16_t g_spi_raw2 = KTH7812_ANGLE_INVALID;
volatile uint16_t g_spi_raw3 = KTH7812_ANGLE_INVALID;
volatile int32_t  g_tube_abs_x10 = 0;
volatile uint8_t  g_tube_abs_valid = 0U;
static int32_t s_tube_abs_last;
static uint8_t s_tube_abs_have;

static int32_t ratio_wrap_diff(int32_t a, int32_t b)
{
    int32_t d = (a - b) % (int32_t)CFG_ENCODER_CPR;

    if (d > (int32_t)CFG_ENCODER_CPR / 2) {
        d -= (int32_t)CFG_ENCODER_CPR;
    } else if (d < -(int32_t)CFG_ENCODER_CPR / 2) {
        d += (int32_t)CFG_ENCODER_CPR;
    }
    return d;
}

void abs_enc_raw_update(void)
{
    uint16_t d1;
    uint16_t d2;
    uint16_t d3;

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }

    d1 = KTH78_ReadAngle(KTH7812_DEV_41);
    d2 = KTH78_ReadAngle(KTH7812_DEV_42);
    d3 = KTH78_ReadAngle(KTH7812_DEV_43);

    g_spi_raw1 = d1;
    g_spi_raw2 = d2;
    g_spi_raw3 = d3;
}

/* 【2026-11-30 删除】spi_pos_sample() 及其累计量已移除：
 * 它是 50 ms 后台累加，单步钳在 ±2048（半圈），高转速下逐样本丢整圈，
 * 得到的 ratio 是混叠残值，不能用来验证 55:56:57。
 * 正确做法：两次停机各读一次 raw，用 t_abz 的 cnt 做解包锚点。 */

void abs_enc_ratio_update(void)
{
    uint16_t dev1;
    int32_t  abz;
    int32_t  d1;
    int32_t  da;
    int32_t  r;

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }
    dev1 = KTH78_ReadAngle(KTH7812_DEV_41);
    if (dev1 == KTH7812_ANGLE_INVALID) {
        g_spi_ratio_x1000 = -1;
        s_ratio_have = 0U;
        return;
    }

    abz = g_enc_count % (int32_t)CFG_ENCODER_CPR;
    if (abz < 0) {
        abz += (int32_t)CFG_ENCODER_CPR;
    }

    if (s_ratio_have == 0U) {
        s_ratio_last_dev2 = dev1;
        s_ratio_last_abz  = abz;
        s_ratio_have      = 1U;
        return;
    }

    d1 = ratio_wrap_diff((int32_t)dev1, (int32_t)s_ratio_last_dev2);
    da = ratio_wrap_diff(abz, s_ratio_last_abz);

    s_ratio_last_dev2 = dev1;
    s_ratio_last_abz  = abz;

    if ((da > -20) && (da < 20)) {
        return;
    }

    r = (int32_t)(((int64_t)d1 * 1000LL) / (int64_t)da);
    if (g_spi_ratio_x1000 == 0) {
        g_spi_ratio_x1000 = r;
    } else {
        g_spi_ratio_x1000 = (g_spi_ratio_x1000 * 3 + r) / 4;
    }
}

/* ============================================================
 * ABS_CAL：dev1 绝对角 + ABZ 增量
 * ============================================================ */
uint8_t g_abs_cal_valid = 0U;
uint8_t g_spi_fault     = 0U;
static volatile uint8_t s_cal_pending = 0U;

static uint8_t read_dev1_stable(uint16_t *out)
{
    uint16_t a;
    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }
    uint16_t b;
    uint16_t c;

    if (out == RT_NULL) {
        return 0U;
    }

    a = KTH78_ReadAngle(KTH7812_DEV_41);
    if (a == KTH7812_ANGLE_INVALID) {
        return 0U;
    }
    b = KTH78_ReadAngle(KTH7812_DEV_41);
    if (b == KTH7812_ANGLE_INVALID) {
        return 0U;
    }
    c = KTH78_ReadAngle(KTH7812_DEV_41);
    if (c == KTH7812_ANGLE_INVALID) {
        return 0U;
    }

    if (((a > b) ? (a - b) : (b - a)) > 2U) {
        return 0U;
    }
    if (((b > c) ? (b - c) : (c - b)) > 2U) {
        return 0U;
    }

    *out = c;
    return 1U;
}

static int32_t abs_cal_wrap_diff(int32_t a, int32_t b)
{
    int32_t d = (a - b) % (int32_t)CFG_ENCODER_CPR;

    if (d > (int32_t)CFG_ENCODER_CPR / 2) {
        d -= (int32_t)CFG_ENCODER_CPR;
    } else if (d < -(int32_t)CFG_ENCODER_CPR / 2) {
        d += (int32_t)CFG_ENCODER_CPR;
    }
    return d;
}

#define ABS_ACQ_INTERVAL_MS   500U
#define ABS_ACQ_TOL_X10       1

static uint8_t  s_acq_active = 0U;
static uint8_t  s_acq_step = 0U;
static uint8_t  s_acq_elec_ok = 0U;
static int32_t  s_acq_candidate;
static uint32_t s_acq_tick;

static uint8_t abs_acq_read_tube(int32_t *tube)
{
    uint8_t  tube_valid = 0U;
    int32_t  tube_off;
    int32_t  abs_x10;

    if ((param_store_abs_tube_offset_load(&tube_off, &tube_valid) != 0) ||
        (tube_valid == 0U)) {
        return 0U;
    }
    if (abs_angle_solve(RT_NULL) != ABS_ANGLE_OK) {
        return 0U;
    }
    if (abs_angle_get_x10(&abs_x10) != ABS_ANGLE_OK) {
        return 0U;
    }

    *tube = abs_x10 + tube_off;
    return 1U;
}

static uint8_t abs_read_raw3_stable(uint16_t raw[3])
{
    uint16_t a[3], b[3];
    uint8_t  i;

    for (i = 0U; i < 3U; i++) {
        a[i] = KTH78_ReadAngle((KTH7812_DEV_DEF)i);
        if (a[i] == KTH7812_ANGLE_INVALID) {
            return 0U;
        }
    }
    for (i = 0U; i < 3U; i++) {
        b[i] = KTH78_ReadAngle((KTH7812_DEV_DEF)i);
        if (b[i] == KTH7812_ANGLE_INVALID) {
            return 0U;
        }
        if (((a[i] > b[i]) ? (a[i] - b[i]) : (b[i] - a[i])) > 2U) {
            return 0U;
        }
        raw[i] = b[i];
    }
    return 1U;
}

/* 首次上电没有筒角初值时：
 *   没有 enc_zero -> 把当前三颗 raw 作为零点，当前筒角=0
 *   已有 enc_zero -> 不改零点，tube_off=0，采用 abs_angle 实际解算值
 * 只执行一次，之后由 AM.tube_abs_valid 阻止重复初始化。
 */
static int8_t abs_tube_init_if_needed(void)
{
    int32_t  tube_off = 0;
    int32_t  abs_x10 = 0;
    uint8_t  tube_valid = 0U;
    uint16_t raw[3];
    uint16_t zero[3];
    uint8_t  had_zero;

    if ((param_store_abs_tube_offset_load(&tube_off, &tube_valid) == 0) &&
        (tube_valid != 0U)) {
        return 1;
    }

    if (abs_read_raw3_stable(raw) == 0U) {
        rt_kprintf("[ABS_CAL] first init: raw invalid\n");
        return -1;
    }

    had_zero = (sys_param_get_enc_zero(zero) != 0U) ? 1U : 0U;
    if (had_zero == 0U) {
        if (sys_param_set_enc_zero(raw[0], raw[1], raw[2]) != 0) {
            rt_kprintf("[ABS_CAL] first init: save enc zero failed\n");
            return -2;
        }
        rt_kprintf("[ABS_CAL] first init: enc zero = %u/%u/%u\n",
                   (unsigned)raw[0], (unsigned)raw[1], (unsigned)raw[2]);
    }

    if (abs_angle_solve(RT_NULL) != ABS_ANGLE_OK) {
        rt_kprintf("[ABS_CAL] first init: abs_angle failed\n");
        return -2;
    }
    if (abs_angle_get_x10(&abs_x10) != ABS_ANGLE_OK) {
        rt_kprintf("[ABS_CAL] first init: abs get failed\n");
        return -2;
    }

    /* 已有零点时采用实际解算角；无零点时刚把当前 raw 设为零，abs=0 */
    tube_off = 0;

    if (param_store_abs_tube_offset_save_now(tube_off) != 0) {
        rt_kprintf("[ABS_CAL] first init: save tube offset failed\n");
        return -2;
    }

    if (had_zero == 0U) {
        g_abs_first_boot_req = 1U;      /* 教 app_main 做举升零点 + 标已标定 */
    }

    rt_kprintf("[ABS_CAL] first init: raw=%u/%u/%u abs=%ld tube_off=%ld zero=%u\n",
               (unsigned)raw[0], (unsigned)raw[1], (unsigned)raw[2],
               (long)abs_x10, (long)tube_off, (unsigned)had_zero);
    return 1;
}

volatile uint8_t g_abs_first_boot_req = 0U;

/* 【2026-12-02】最近一次全扫的结果，供"是否需要微动打破模糊"判断 */
static volatile abs_angle_err_t s_last_solve_err = ABS_ANGLE_ERR_NOT_INIT;

/* 精确锚点：(solver cnt, hw encoder count) 同一时刻的一对值。
 * 由上电 acquire 成功时建立，供 t_abs_cmp 把 ABZ 增量换算成期望码值。 */
int32_t  g_cmp_anchor_cnt = 0;
int32_t  g_cmp_anchor_enc = 0;
uint8_t  g_cmp_anchor_ok  = 0U;
int32_t  g_cmp_anchor_d0  = 0;
uint8_t  g_cmp_anchor_d0_ok = 0U;

void abs_enc_cmp_set_anchor(int32_t cnt, int32_t enc)
{
    g_cmp_anchor_cnt = cnt;
    g_cmp_anchor_enc = enc;
    g_cmp_anchor_ok  = 1U;
    rt_kprintf("[ABS_CAL] anchor: cnt=%ld enc=%ld\n", (long)cnt, (long)enc);
}   /* 1 = 需要做首次自标定（举升零点+标已标定） */

/* 【2026-12-02】把"当前 SPI 解算值"重新定义为绝对筒角 0°（CAN 标定零位用）。
 * 返回 0 成功；-1 解算失败；-2 落盘失败。 */
int app_abs_zero_tube(void)
{
    int32_t abs_x10;

    if (abs_angle_solve(RT_NULL) != ABS_ANGLE_OK) {
        return -1;
    }
    if (abs_angle_get_x10(&abs_x10) != ABS_ANGLE_OK) {
        return -1;
    }
    if (param_store_abs_tube_offset_save_now(-abs_x10) != 0) {
        return -2;
    }
    abs_tube_abs_set(0);
    rt_kprintf("[ABS_CAL] tube zeroed: abs=%ld -> tube_off=%ld\n",
               (long)abs_x10, (long)(-abs_x10));
    return 0;
}

/* ============================================================
 * 【2026-12-02】重新标定绝对筒角基准：把当前三颗 SPI 原始值重存为基准，
 * 并把当前位置定义为筒角 0°。
 *
 * 与首次自标定完全同构，**不依赖任何旧基准的解算结果**：
 *   重存后 corr_n = (raw_n - enc_zero_n) mod 4096 = 0
 *   → 游标在 k=0 处 r1=r2=0，必然最优匹配，不存在 NO_MATCH。
 *
 * 返回 0 成功；-1 三颗读数不稳；-2 存零位失败；-3 存 tube_off 失败。
 * ============================================================ */
int abs_tube_rebaseline(void)
{
    uint16_t raw[3];

    if (abs_read_raw3_stable(raw) == 0U) {
        rt_kprintf("[ABS_CAL] rebaseline: raw unstable\n");
        return -1;
    }
    if (sys_param_set_enc_zero(raw[0], raw[1], raw[2]) != 0) {
        rt_kprintf("[ABS_CAL] rebaseline: save enc zero failed\n");
        return -2;
    }
    if (param_store_abs_tube_offset_save_now(0) != 0) {
        rt_kprintf("[ABS_CAL] rebaseline: save tube_off failed\n");
        return -3;
    }

    /* 重存后立刻解算一次：此时必成功，顺带把 abs_angle 状态刷成有效，
     * 下一拍 swing_angle_update() 会自动清掉 SOLVE 故障位并投 CLEAR。 */
    (void)abs_angle_solve(RT_NULL);

    g_spi_fault      = 0U;
    g_tube_abs_valid = 1U;
    g_abs_cal_valid  = 1U;
    abs_tube_abs_set(0);

    rt_kprintf("[ABS_CAL] rebaseline: raw=%u/%u/%u -> tube=0.0deg (current)\n",
               (unsigned)raw[0], (unsigned)raw[1], (unsigned)raw[2]);
    return 0;
}

/* ============================================================
 * 【2026-12-02】筒角改为 count 级跟踪
 * ------------------------------------------------------------
 * 旧实现按 g_swing_angle.current_angle_x10 累加，每拍增量被量化到
 * 0.1 度（= 1228.8 个 dev1 计数），既丢精度又没法与 ABZ 原始计数对照。
 *
 * 新实现：内部保存 s_tube_cnt（dev1 计数域，1 count 精度），
 *   每 50 ms 用 hw_encoder_get_count() 的增量累加，
 *   只在输出时换算成 x10（0.1 度）给显示/状态帧/软限位用。
 *
 * 计数与角度的换算是 abs_angle_get_mdeg() 的逆运算：
 *   mdeg = cnt * out_md_num / out_md_den
 * ============================================================ */
static int32_t s_tube_cnt       = 0;      /* 筒角（dev1 计数域，物理方向） */
static int32_t s_tube_enc_last  = 0;      /* 上一拍的 ABZ 原始计数 */
static uint8_t s_tube_cnt_ok    = 0U;

/* 计数 → x10（0.1 度），四舍五入 */
static int32_t _tube_x10_from_cnt(int32_t cnt)
{
    const mech_rt_t *rt = mech_get_rt();
    int64_t num, den;
    int32_t mdeg;

    if ((rt == RT_NULL) || (rt->out_md_num == 0U) || (rt->out_md_den == 0U)) {
        return 0;
    }
    num = (int64_t)cnt * (int64_t)rt->out_md_num;
    den = (int64_t)rt->out_md_den;
    mdeg = (int32_t)((num >= 0) ? ((num + den / 2) / den)
                                : (-((-num + den / 2) / den)));
    return (mdeg >= 0) ? ((mdeg + 50) / 100) : (-((-mdeg + 50) / 100));
}

/* x10 → 计数（_tube_x10_from_cnt 的逆） */
static int32_t _tube_cnt_from_x10(int32_t x10)
{
    const mech_rt_t *rt = mech_get_rt();
    int64_t mdeg;

    if ((rt == RT_NULL) || (rt->out_md_num == 0U)) {
        return 0;
    }
    mdeg = (int64_t)x10 * 100;
    return (int32_t)((mdeg * (int64_t)rt->out_md_den) / (int64_t)rt->out_md_num);
}

void abs_tube_abs_set(int32_t tube_x10)
{
    g_tube_abs_x10  = tube_x10;
    s_tube_cnt      = _tube_cnt_from_x10(tube_x10);
    s_tube_enc_last = hw_encoder_get_count();
    s_tube_cnt_ok   = 1U;
    s_tube_abs_last = g_swing_angle.current_angle_x10;
    s_tube_abs_have = 1U;
    g_tube_abs_valid = 1U;
}

int32_t abs_tube_get_cnt(void)
{
    return s_tube_cnt;
}

void abs_tube_abs_update(void)
{
    int32_t enc;
    int32_t d;

    enc = hw_encoder_get_count();

    /* 首拍：没有种子时按"相对筒角"起算（与旧语义一致），
     * 只建基线不累加。 */
    if (s_tube_cnt_ok == 0U) {
        int32_t cur = g_swing_angle.current_angle_x10;

        cur = (g_swing_dir_polarity != 0U) ? -cur : cur;
        s_tube_cnt      = _tube_cnt_from_x10(cur);
        s_tube_enc_last = enc;
        s_tube_cnt_ok   = 1U;
        if (s_tube_abs_have == 0U) {
            s_tube_abs_last = g_swing_angle.current_angle_x10;
            s_tube_abs_have = 1U;
        }
        return;
    }

    /* 增量：直接取 ABZ 计数差（1 count 精度，无量化） */
    d = enc - s_tube_enc_last;
    if (d == 0) {
        return;
    }
    s_tube_enc_last = enc;

    /* ABZ 计数与解算 cnt 同向（实测 d≈0），这里按物理方向累加 */
    s_tube_cnt += d;
    g_tube_abs_x10 = _tube_x10_from_cnt(s_tube_cnt);
    s_tube_abs_last = g_swing_angle.current_angle_x10;
    return;
}

/* ---------------- 旧实现（保留备查，已不再调用） ---------------- */
#if 0
void abs_tube_abs_update_x10(void)
{
    int32_t cur;
    int32_t d;

    cur = g_swing_angle.current_angle_x10;

    /* 【2026-11-30 解耦】没有绝对种子时不冻结，退化为"相对筒角"。
     *
     * 上电 acquire 失败（游标解不出）时 g_tube_abs_valid 仍为 0，但 ABZ
     * 增量是有效的，筒角照样应该能看、能累加。语义：
     *   g_tube_abs_valid = 1 → g_tube_abs_x10 = 绝对筒角（SPI 种子 + 增量）
     *   g_tube_abs_valid = 0 → g_tube_abs_x10 = 相对筒角（以 ABZ 零点为基准）
     * 首个 tick 只建基线、不累加；一旦 abs_tube_abs_set() 拿到种子，
     * 会把 g_tube_abs_x10 改写成绝对值并重置基线。 */
    if (s_tube_abs_have == 0U) {
        g_tube_abs_x10  = (g_swing_dir_polarity != 0U) ? -cur : cur;
        s_tube_abs_last = cur;
        s_tube_abs_have = 1U;
        return;
    }

    d = cur - s_tube_abs_last;

    /* swing 可能被 UI 反向；tube_abs 始终按物理/abs 方向累计 */
    if (g_swing_dir_polarity != 0U) {
        d = -d;
    }
    g_tube_abs_x10 += d;
    s_tube_abs_last = cur;
}
#endif /* 旧 x10 累加实现 */

/* 【2026-12-02】锚点：把"解算 cnt"与"ABZ 计数"在同一时刻绑定。
 * 由上电 acquire 成功时建立 —— 那是全机最可信的一次绝对解算，
 * 之后 t_abs_cmp 用它把 ABZ 增量换算成 dev1/dev2/dev3 的期望码值。
 * （以前是在 t_abs_cmp 首次调用时建立，若那次恰好别名就会全程偏 56 圈） */
extern void abs_enc_cmp_set_anchor(int32_t cnt, int32_t enc);

static void abs_acq_apply_tube(int32_t tube_use)
{
    /* 绝对筒角 */
    abs_tube_abs_set(tube_use);

    /* 用这次"可信的绝对解算"建立 ABZ↔cnt 锚点 */
    {
        abs_angle_state_t ast;
        int32_t enc_now = hw_encoder_get_count();

        abs_angle_get_state(&ast);
        abs_enc_cmp_set_anchor(ast.cnt_accum, enc_now);
    }

    /* 【2026-12-02】用绝对角对齐 ABZ 链零点：此后 axis_tube_x10() 恒等于
     * 绝对筒角，ABZ 增量继续维护。上电/故障恢复都走这里。 */
    swing_axis_sync_zero_from_abs(tube_use);
}

void abs_enc_angle_start(void)
{
    param_abs_cal_payload_t p;
    uint16_t dev1;
    int32_t  abz;
    int32_t  delta;
    uint8_t  elec_ok = 0U;

    if (s_acq_active != 0U) {
        return;
    }

    g_abs_cal_valid = 0U;

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }

    if ((param_abs_cal_load(&p) == 0) && ((p.valid & 0x01U) != 0U)) {
        if (read_dev1_stable(&dev1) != 0U) {
            abz = g_enc_count % (int32_t)CFG_ENCODER_CPR;
            if (abz < 0) {
                abz += (int32_t)CFG_ENCODER_CPR;
            }
            delta = abs_cal_wrap_diff((int32_t)dev1, p.dev1_elec_offset);
            abz = (abz - delta) % (int32_t)CFG_ENCODER_CPR;
            if (abz < 0) {
                abz += (int32_t)CFG_ENCODER_CPR;
            }
            g_enc_elec_offset = abz;
            g_enc_elec_dir = p.elec_dir;
            g_motor_is_aligned = 1U;
            elec_ok = 1U;
            rt_kprintf("[ABS_CAL] electrical restored: dev1=%u off=%ld dir=%d\n",
                       (unsigned)dev1, (long)p.dev1_elec_offset,
                       (int)p.elec_dir);
        } else {
            g_spi_fault = 1U;
            rt_kprintf("[ABS_CAL] acquire: dev1 invalid\n");
        }
    } else {
        rt_kprintf("[ABS_CAL] acquire: no valid electrical calibration\n");
    }

    {
        int8_t rc = abs_tube_init_if_needed();

        if (rc <= 0) {
            g_abs_cal_valid = 0U;
            if (rc == -1) {
                g_spi_fault = 1U;   /* SPI raw invalid: let stop_poll retry */
            }
            return;
        }
    }

    s_acq_elec_ok = elec_ok;
    s_acq_step = 0U;
    s_acq_tick = rt_tick_get();
    s_acq_active = 1U;
    rt_kprintf("[ABS_CAL] acquire start: 3x500ms (elec=%u)\n",
               (unsigned)elec_ok);
}

void abs_enc_angle_poll(void)
{
    int32_t tube;

    if (s_acq_active == 0U) {
        return;
    }
    if ((rt_tick_get() - s_acq_tick) < rt_tick_from_millisecond(ABS_ACQ_INTERVAL_MS)) {
        return;
    }

    if (abs_acq_read_tube(&tube) == 0U) {
        s_acq_active = 0U;
        g_abs_cal_valid = 0U;
        rt_kprintf("[ABS_CAL] acquire abort: tube read invalid\n");
        return;
    }

    if (s_acq_step == 0U) {
        s_acq_candidate = tube;
        s_acq_step = 1U;
        s_acq_tick = rt_tick_get();
        rt_kprintf("[ABS_CAL] sample1=%ld\n", (long)tube);
        return;
    }

    if (abs(tube - s_acq_candidate) > ABS_ACQ_TOL_X10) {
        s_acq_candidate = tube;
        s_acq_step = 1U;
        s_acq_tick = rt_tick_get();
        rt_kprintf("[ABS_CAL] sample mismatch, restart at %ld\n", (long)tube);
        return;
    }

    s_acq_step++;
    s_acq_tick = rt_tick_get();
    rt_kprintf("[ABS_CAL] sample%u=%ld\n", (unsigned)s_acq_step, (long)tube);

    if (s_acq_step >= 3U) {
        abs_acq_apply_tube(tube);
        s_acq_active = 0U;
        g_abs_cal_valid = (s_acq_elec_ok != 0U) ? 1U : 0U;
        g_spi_fault = 0U;
        rt_kprintf("[ABS_CAL] acquired: tube=%ld (3 samples, elec=%u)\n",
                   (long)tube, (unsigned)s_acq_elec_ok);
    }
}

void abs_enc_boot_init(void)
{
    abs_enc_angle_start();
}

void abs_enc_mode3_done(void)
{
    s_cal_pending = 1U;
}

void abs_enc_cal_poll(void)
{
    param_abs_cal_payload_t p;
    uint16_t dev1;
    int32_t  abz;
    int32_t  delta;

    if (s_cal_pending == 0U) {
        return;
    }
    s_cal_pending = 0U;

    if (read_dev1_stable(&dev1) == 0U) {
        g_spi_fault = 1U;
        g_abs_cal_valid = 0U;
        rt_kprintf("[ABS_CAL] mode3: dev1 invalid, slow save skipped\n");
        return;
    }

    if (param_abs_cal_load(&p) != 0) {
        memset(&p, 0, sizeof(p));
        p.rec_magic = PARAM_MAGIC_ABS_CAL;
        p.cpr = (uint16_t)CFG_ENCODER_CPR;
        p.pole_pairs = (uint8_t)CFG_MOTOR_POLE_PAIRS;
    }

    abz = g_enc_count % (int32_t)CFG_ENCODER_CPR;
    if (abz < 0) {
        abz += (int32_t)CFG_ENCODER_CPR;
    }

    delta = abs_cal_wrap_diff((int32_t)dev1, (int32_t)g_enc_elec_offset);
    p.rec_magic = PARAM_MAGIC_ABS_CAL;
    p.dev1_elec_offset = (int32_t)dev1;
    p.cpr = (uint16_t)CFG_ENCODER_CPR;
    p.pole_pairs = (uint8_t)CFG_MOTOR_POLE_PAIRS;
    p.elec_dir = g_enc_elec_dir;
    p.valid = 0x01U;
    p.calib_count++;

    (void)delta;
    (void)abz;

    if (param_abs_cal_save_now(&p) == 0) {
        g_spi_fault = 0U;
        g_abs_cal_valid = 1U;
        rt_kprintf("[ABS_CAL] saved: dev1=%u dir=%d cpr=%u pole=%u\n",
                   (unsigned)dev1, (int)g_enc_elec_dir,
                   (unsigned)p.cpr, (unsigned)p.pole_pairs);
    } else {
        g_abs_cal_valid = 0U;
        rt_kprintf("[ABS_CAL] save FAILED\n");
    }
}

static uint8_t abs_enc_read_raw(uint16_t raw[3])
{
    uint8_t i;

    for (i = 0U; i < 3U; i++) {
        raw[i] = KTH78_ReadAngle((KTH7812_DEV_DEF)i);
        if (raw[i] == KTH7812_ANGLE_INVALID) {
            return 0U;
        }
    }
    return 1U;
}

static uint8_t abs_enc_raw_near(const uint16_t a[3], const uint16_t b[3])
{
    uint8_t i;

    for (i = 0U; i < 3U; i++) {
        int32_t d = (int32_t)a[i] - (int32_t)b[i];

        if (d < 0) {
            d = -d;
        }
        if (d > ABS_ENC_INIT_TOL) {
            return 0U;
        }
    }
    return 1U;
}

void abs_enc_monitor_hw_init(void)
{
    bsp_dev_spi_init();
    s_mon.hw_ready = 1U;
    rt_kprintf("[ABSENC] SPI1 KTH7812 x3 hw init done\n");
}

int abs_enc_monitor_start(void)
{
    uint16_t first[3];
    uint16_t now[3];
    uint8_t  i;
    int32_t  x10 = 0;

    if (s_mon.hw_ready == 0U) {
        return -1;
    }

    if (abs_enc_read_raw(first) == 0U) {
        rt_kprintf("[ABSENC] init: read failed\n");
        s_mon.init_valid = 0U;
        s_mon.started = 1U;
        return -1;
    }

    /* 连续 3 次，每次都与第一次在 ±2 LSB 内 */
    for (i = 0U; i < 2U; i++) {
        rt_thread_mdelay(2);
        if ((abs_enc_read_raw(now) == 0U) || (abs_enc_raw_near(first, now) == 0U)) {
            rt_kprintf("[ABSENC] init: sample unstable\n");
            s_mon.init_valid = 0U;
            s_mon.started = 1U;
            return -1;
        }
    }

    for (i = 0U; i < 3U; i++) {
        s_mon.raw[i] = first[i];
    }

    if (abs_angle_solve(RT_NULL) == ABS_ANGLE_OK) {
        (void)abs_angle_get_x10(&x10);
        s_mon.angle_x10 = x10;
        rt_kprintf("[ABSENC] init ok: raw=%u/%u/%u angle=%ld x10\n",
                   (unsigned)first[0], (unsigned)first[1], (unsigned)first[2],
                   (long)x10);
    } else {
        rt_kprintf("[ABSENC] init: SPI ok, solve failed\n");
    }

    s_mon.init_valid = 1U;
    s_mon.started = 1U;
    s_mon.online = 1U;
    s_mon.fail_cnt = 0U;
    s_mon.ok_cnt = ABS_ENC_OK_LIMIT;

    return 0;
}

void abs_enc_monitor_task_50ms(void)
{
    uint16_t raw[3];
    uint8_t ok;

    if ((s_mon.started == 0U) || (s_mon.hw_ready == 0U)) {
        return;
    }

    /* 模拟模式：不读 SPI、不判离线，完全屏蔽该故障 */
    if (s_mon.sim_mode != 0U) {
        return;
    }

    ok = abs_enc_read_raw(raw);
    if (ok != 0U) {
        uint8_t i;

        for (i = 0U; i < 3U; i++) {
            s_mon.raw[i] = raw[i];
        }
        s_mon.fail_cnt = 0U;
        if (s_mon.ok_cnt < ABS_ENC_OK_LIMIT) {
            s_mon.ok_cnt++;
        }
        if ((s_mon.ok_cnt >= ABS_ENC_OK_LIMIT) && (s_mon.online == 0U)) {
            s_mon.online = 1U;
            /* 故障源接线放到“未校准模式”阶段；本阶段只记录在线状态。 */
            rt_kprintf("[ABSENC] online (3 valid)\n");
        }
    } else {
        s_mon.ok_cnt = 0U;
        if (s_mon.fail_cnt < ABS_ENC_FAIL_LIMIT) {
            s_mon.fail_cnt++;
        }
        if ((s_mon.fail_cnt >= ABS_ENC_FAIL_LIMIT) && (s_mon.online != 0U)) {
            s_mon.online = 0U;
            /* 故障源接线放到“未校准模式”阶段；本阶段只记录在线状态。 */
            rt_kprintf("[ABSENC] OFFLINE (3 invalid)\n");
        }
    }
}

int abs_enc_monitor_calibrate(void)
{
    int32_t x10 = 0;
    abs_angle_err_t e;

    if (abs_enc_read_raw(s_mon.raw) == 0U) {
        rt_kprintf("[ABSENC] calib: read failed\n");
        return -1;
    }

    e = abs_angle_solve(RT_NULL);
    if (e == ABS_ANGLE_OK) {
        (void)abs_angle_get_x10(&x10);
        s_mon.angle_x10 = x10;
    }

    rt_kprintf("[ABSENC] calib: raw=%u/%u/%u solve=%s angle=%ld x10\n",
               (unsigned)s_mon.raw[0], (unsigned)s_mon.raw[1],
               (unsigned)s_mon.raw[2], abs_angle_err_name(e), (long)x10);

    return (e == ABS_ANGLE_OK) ? 0 : -1;
}

void abs_enc_monitor_get(abs_enc_monitor_t *out)
{
    if (out != RT_NULL) {
        *out = s_mon;
    }
}

uint8_t abs_enc_monitor_is_online(void)
{
    return s_mon.online;
}

uint8_t abs_enc_monitor_init_valid(void)
{
    return s_mon.init_valid;
}

/* ============================================================
 * 模拟模式：把 SPI 校准视为“每次通过”，屏蔽离线故障
 * ============================================================ */
void abs_enc_monitor_set_sim(uint8_t on)
{
    sys_param_t *sp = sys_param_get();

    if (on != 0U) {
        s_saved_calibrated = sp->is_calibrated;
        s_mon.sim_mode = 1U;
        s_mon.online   = 1U;
        s_mon.init_valid = 1U;
        s_mon.fail_cnt = 0U;
        s_mon.ok_cnt   = ABS_ENC_OK_LIMIT;
        sp->is_calibrated = 1U;      /* 仅 RAM，不写 Flash */
        rt_kprintf("[ABSENC] SIM ON: SPI fault masked, calib=1 (RAM)\n");
    } else {
        s_mon.sim_mode = 0U;
        s_mon.online   = 0U;
        s_mon.init_valid = 0U;
        sp->is_calibrated = s_saved_calibrated;
        rt_kprintf("[ABSENC] SIM OFF: restore calib=%u\n",
                   (unsigned)s_saved_calibrated);
    }
}

/* ============================================================
 * msh: t_absenc
 * ============================================================ */
static void cmd_t_absenc(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    rt_kprintf("[ABSENC] hw=%u started=%u init=%u online=%u fail=%u ok=%u sim=%u\n",
               (unsigned)s_mon.hw_ready, (unsigned)s_mon.started,
               (unsigned)s_mon.init_valid, (unsigned)s_mon.online,
               (unsigned)s_mon.fail_cnt, (unsigned)s_mon.ok_cnt,
               (unsigned)s_mon.sim_mode);
    rt_kprintf("[ABSENC] raw=%u/%u/%u angle=%ld x10\n",
               (unsigned)s_mon.raw[0], (unsigned)s_mon.raw[1],
               (unsigned)s_mon.raw[2], (long)s_mon.angle_x10);
    abs_enc_monitor_calibrate();
}
MSH_CMD_EXPORT_ALIAS(cmd_t_absenc, t_absenc, ABS encoder monitor status);

/* ============================================================
 * msh: t_spiabs
 *   一次性读取 3 颗 KTH7812，不启动周期监控。
 *   即使 BSP_USING_SPI_ABS_MONITOR=0 也可用来确认 SPI 通讯。
 * ============================================================ */
static void cmd_t_spiabs(int argc, char **argv)
{
    uint16_t raw[3];
    uint16_t angle[3];
    uint8_t  ok = 1U;
    uint8_t  i;

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }

    if (s_mon.hw_ready == 0U) {
        rt_kprintf("[SPIABS] SPI init failed\n");
        return;
    }

    for (i = 0U; i < 3U; i++) {
        raw[i]   = KTH78_ReadAngleRaw((KTH7812_DEV_DEF)i);
        angle[i] = KTH78_ReadAngle((KTH7812_DEV_DEF)i);

        if (angle[i] == KTH7812_ANGLE_INVALID) {
            ok = 0U;
        }

        rt_kprintf("[SPIABS] dev%d raw=0x%04X angle=%u %s\n",
                   (int)(i + 1U),
                   (unsigned)raw[i],
                   (unsigned)angle[i],
                   (angle[i] == KTH7812_ANGLE_INVALID) ? "INVALID" : "OK");
    }

    rt_kprintf("[SPIABS] result=%s\n", (ok != 0U) ? "OK" : "FAIL");
}
MSH_CMD_EXPORT_ALIAS(cmd_t_spiabs, t_spiabs, one-shot read SPI KTH7812 x3);

/* 【2026-11-30 删除 t_spi_pos】
 * 原因：它是 50 ms 后台累计量，单步钳在 ±2048，>600 rpm 逐样本丢整圈，
 * ratio_x1000 在高速下是混叠残值（实测 1500 rpm 得到 827:655）。
 * 验证 55:56:57 改用两次停机采样：
 *   t_abz        -> 取 cnt 作解包锚点
 *   t_spiabs     -> 取三颗 raw
 *   t_ang_probe  -> 取 k / r1 / r2（纯函数，不改状态、不触发 FAULT）
 * 传动比/ppm 由两点 (cnt, raw) 离线解算，与转速无关。 */

/* ============================================================
 * msh: t_spi_abz
 *   打印 dev1/dev2/dev3 三颗原始角度、与 ABZ 的差值，以及两次调用间的传动比。
 *   单位均为 count（0~CPR-1）。
 * ============================================================ */
static void cmd_t_spi_abz(int argc, char **argv)
{
    static uint8_t  s_rate_have;
    static uint16_t s_rate_ref1;
    static uint16_t s_rate_ref2;
    static uint16_t s_rate_ref3;
    uint16_t dev1;
    uint16_t dev2;
    uint16_t dev3;
    int32_t  abz;
    int32_t  raw1;
    int32_t  raw2;
    int32_t  raw3;
    int32_t  diff1;
    int32_t  diff2;
    int32_t  diff3;
    int32_t  half;

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }

    dev1 = KTH78_ReadAngle(KTH7812_DEV_41);
    dev2 = KTH78_ReadAngle(KTH7812_DEV_42);
    dev3 = KTH78_ReadAngle(KTH7812_DEV_43);

    if ((dev1 == KTH7812_ANGLE_INVALID) ||
        (dev2 == KTH7812_ANGLE_INVALID) ||
        (dev3 == KTH7812_ANGLE_INVALID)) {
        rt_kprintf("[SPI_ABZ] invalid dev1=%u dev2=%u dev3=%u\n",
                   (unsigned)dev1, (unsigned)dev2, (unsigned)dev3);
        return;
    }

    abz = g_enc_count % (int32_t)CFG_ENCODER_CPR;
    if (abz < 0) {
        abz += (int32_t)CFG_ENCODER_CPR;
    }

    half = (int32_t)CFG_ENCODER_CPR / 2;

    raw1 = (int32_t)dev1 - abz;
    diff1 = raw1;
    while (diff1 > half)  { diff1 -= (int32_t)CFG_ENCODER_CPR; }
    while (diff1 < -half) { diff1 += (int32_t)CFG_ENCODER_CPR; }

    raw2 = (((int32_t)CFG_ENCODER_CPR - (int32_t)dev2) %
            (int32_t)CFG_ENCODER_CPR) - abz;
    diff2 = raw2;
    while (diff2 > half)  { diff2 -= (int32_t)CFG_ENCODER_CPR; }
    while (diff2 < -half) { diff2 += (int32_t)CFG_ENCODER_CPR; }

    raw3 = (((int32_t)CFG_ENCODER_CPR - (int32_t)dev3) %
            (int32_t)CFG_ENCODER_CPR) - abz;
    diff3 = raw3;
    while (diff3 > half)  { diff3 -= (int32_t)CFG_ENCODER_CPR; }
    while (diff3 < -half) { diff3 += (int32_t)CFG_ENCODER_CPR; }

    rt_kprintf("[SPI_ABZ] dev1=%u abz=%ld raw=%ld diff=%ld (count)\n",
               (unsigned)dev1, (long)abz, (long)raw1, (long)diff1);
    rt_kprintf("[SPI_ABZ] dev2=%u abz=%ld raw=%ld diff=%ld (count, dir inverted)\n",
               (unsigned)dev2, (long)abz, (long)raw2, (long)diff2);
    rt_kprintf("[SPI_ABZ] dev3=%u abz=%ld raw=%ld diff=%ld (count, dir inverted)\n",
               (unsigned)dev3, (long)abz, (long)raw3, (long)diff3);

    if ((argc >= 2) && (strcmp(argv[1], "reset") == 0)) {
        s_rate_ref1 = dev1;
        s_rate_ref2 = (uint16_t)(((int32_t)CFG_ENCODER_CPR - (int32_t)dev2)
                                 % (int32_t)CFG_ENCODER_CPR);
        s_rate_ref3 = (uint16_t)(((int32_t)CFG_ENCODER_CPR - (int32_t)dev3)
                                 % (int32_t)CFG_ENCODER_CPR);
        s_rate_have = 1U;
        rt_kprintf("[SPI_ABZ] rate ref set: dev1=%u dev2=%u dev3=%u\n",
                   (unsigned)s_rate_ref1, (unsigned)s_rate_ref2,
                   (unsigned)s_rate_ref3);
        return;
    }

    if (s_rate_have == 0U) {
        s_rate_ref1 = dev1;
        s_rate_ref2 = (uint16_t)(((int32_t)CFG_ENCODER_CPR - (int32_t)dev2)
                                 % (int32_t)CFG_ENCODER_CPR);
        s_rate_ref3 = (uint16_t)(((int32_t)CFG_ENCODER_CPR - (int32_t)dev3)
                                 % (int32_t)CFG_ENCODER_CPR);
        s_rate_have = 1U;
        rt_kprintf("[SPI_ABZ] rate ref auto-set\n");
        return;
    }

    {
        int32_t c1 = (int32_t)dev1;
        int32_t c2 = ((int32_t)CFG_ENCODER_CPR - (int32_t)dev2)
                     % (int32_t)CFG_ENCODER_CPR;
        int32_t c3 = ((int32_t)CFG_ENCODER_CPR - (int32_t)dev3)
                     % (int32_t)CFG_ENCODER_CPR;
        int32_t d1 = ratio_wrap_diff(c1, (int32_t)s_rate_ref1);
        int32_t d2 = ratio_wrap_diff(c2, (int32_t)s_rate_ref2);
        int32_t d3 = ratio_wrap_diff(c3, (int32_t)s_rate_ref3);
        int32_t r2 = 0;
        int32_t r3 = 0;

        if ((d1 > -4) && (d1 < 4)) {
            rt_kprintf("[SPI_ABZ] rate d1=%ld d2=%ld d3=%ld (d1 too small)\n",
                       (long)d1, (long)d2, (long)d3);
        } else {
            r2 = (int32_t)(((int64_t)d2 * 1000LL) / (int64_t)d1);
            r3 = (int32_t)(((int64_t)d3 * 1000LL) / (int64_t)d1);
            rt_kprintf("[SPI_ABZ] rate d1=%ld d2=%ld d3=%ld ratio_x1000=1000:%ld:%ld\n",
                       (long)d1, (long)d2, (long)d3, (long)r2, (long)r3);
        }
    }
}
MSH_CMD_EXPORT_ALIAS(cmd_t_spi_abz, t_spi_abz, print dev1/2/3 vs ABZ diff and rate);

void abs_enc_stop_poll(void)
{
    static uint8_t s_fail_cnt;
    static uint8_t s_ok_cnt;
    uint16_t dev1;

    /* 只在回转轴停止时监测 */
    if (swing_axis_is_idle() == 0U) {
        return;
    }

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }

    dev1 = KTH78_ReadAngle(KTH7812_DEV_41);
    if (dev1 == KTH7812_ANGLE_INVALID) {
        s_ok_cnt = 0U;
        if (s_fail_cnt < 3U) {
            s_fail_cnt++;
        }
        if ((s_fail_cnt >= 3U) && (g_spi_fault == 0U)) {
            g_spi_fault = 1U;
            g_abs_cal_valid = 0U;
            rt_kprintf("[ABS_CAL] SPI fault: dev1 invalid x3\n");
        }
        return;
    }

    s_fail_cnt = 0U;

    /* 【2026-12-02】绝对角缺失时的周期重试（2 s 一次）：
     * 覆盖 acquire abort（tube read invalid）/ 电角度故障恢复 / 上电解算失败。
     * 只在轴静止且无 SPI 故障时重试，避免打断正常流程。 */
    /* 【2026-12-02 重构】运行期不再周期重解算。
     * 只有在"从未锚定成功"且上次不是"模糊（需要微动打破）"时才重试。 */
    if ((g_tube_abs_valid == 0U) && (g_spi_fault == 0U) && (s_acq_active == 0U) &&
        (s_last_solve_err != ABS_ANGLE_ERR_AMBIGUOUS)) {
        static uint32_t s_retry_tick = 0U;

        if ((s_retry_tick == 0U) ||
            ((rt_tick_get() - s_retry_tick) >= rt_tick_from_millisecond(2000U))) {
            s_retry_tick = rt_tick_get();
            rt_kprintf("[ABS_CAL] retry acquire (tube_abs invalid, 2s backoff)\n");
            abs_enc_angle_start();
        }
    }

    if (g_spi_fault == 0U) {
        return;
    }

    if (s_ok_cnt < 3U) {
        s_ok_cnt++;
    }
    if (s_ok_cnt >= 3U) {
        s_ok_cnt = 0U;
        rt_kprintf("[ABS_CAL] SPI recovered: dev1 valid x3\n");
        abs_enc_angle_start();
    }
}

/* ============================================================
 * msh: t_tube_dbg
 *   同时打印 ABZ / swing / abs / 零点 / 最终筒角
 * ============================================================ */
static void _tube_dbg_once(void)
{
    uint16_t raw1;
    uint16_t raw2;
    uint16_t raw3;
    uint16_t zero[3] = {0U, 0U, 0U};
    int32_t  abs_x10 = 0;
    int32_t  tube_off = 0;
    uint8_t  tube_valid = 0U;
    abs_angle_err_t err = ABS_ANGLE_OK;
    int32_t  abz;

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }

    raw1 = KTH78_ReadAngle(KTH7812_DEV_41);
    raw2 = KTH78_ReadAngle(KTH7812_DEV_42);
    raw3 = KTH78_ReadAngle(KTH7812_DEV_43);

    (void)sys_param_get_enc_zero(zero);
    (void)param_store_abs_tube_offset_load(&tube_off, &tube_valid);

    err = abs_angle_solve(&err);
        s_last_solve_err = err;   /* f0r dither policy */
    if (err == ABS_ANGLE_OK) {
        (void)abs_angle_get_x10(&abs_x10);
    }

    abz = g_enc_count % (int32_t)CFG_ENCODER_CPR;
    if (abz < 0) {
        abz += (int32_t)CFG_ENCODER_CPR;
    }

    rt_kprintf("[TD] abz=%ld swing=%ld zero=%ld\n",
               (long)abz, (long)g_swing_angle.current_angle_x10,
               (long)g_swing_angle.encoder_zero_offset);
    rt_kprintf("[TD] raw=%u/%u/%u cache=%u/%u/%u\n",
               (unsigned)raw1, (unsigned)raw2, (unsigned)raw3,
               (unsigned)g_spi_raw1, (unsigned)g_spi_raw2, (unsigned)g_spi_raw3);
    rt_kprintf("[TD] enc_zero=%u/%u/%u valid=%u\n",
               (unsigned)zero[0], (unsigned)zero[1], (unsigned)zero[2],
               (unsigned)(sys_param_get_enc_zero(zero) ? 1U : 0U));
    rt_kprintf("[TD] abs=%ld err=%s tube_off=%ld tube_valid=%u\n",
               (long)abs_x10, abs_angle_err_name(err),
               (long)tube_off, (unsigned)tube_valid);
    rt_kprintf("[TD] tube_abs=%ld valid=%u abs_cal_valid=%u spi_fault=%u\n",
               (long)g_tube_abs_x10, (unsigned)g_tube_abs_valid,
               (unsigned)g_abs_cal_valid, (unsigned)g_spi_fault);
    {
        /* 【2026-12-02】齿轮比验证：SPI 现场解算 vs ABZ 累计
         *   spi = abs_x10 + tube_off   （三颗 + 存的基准 + 齿比，现场算出来）
         *   abz = g_tube_abs_x10       （上电种子 + ABZ 增量）
         * 两者一致 ⇒ 齿比换算正确；偏差随行程变大 ⇒ 齿比或 dev3 精度有问题。 */
        int32_t spi = (err == ABS_ANGLE_OK) ? (abs_x10 + tube_off) : 0;

        rt_kprintf("[CMP] spi=%ld abz=%ld diff=%ld (x10, 1=0.1deg)\n",
                   (long)spi, (long)g_tube_abs_x10,
                   (long)(spi - g_tube_abs_x10));
    }
}
/* t_tube_dbg           一次详细输出
 * t_tube_dbg <n> <ms>  循环 n 次、间隔 ms，只打对比行（边转边看齿比是否一致） */
static void cmd_t_tube_dbg(int argc, char **argv)
{
    int32_t  n  = 1;
    int32_t  ms = 0;
    int32_t  i;

    if (argc >= 2) {
        n = (int32_t)atoi(argv[1]);
        if (n <= 0) { n = 1; }
        if (n > 1000) { n = 1000; }
    }
    if (argc >= 3) {
        ms = (int32_t)atoi(argv[2]);
        if (ms < 0) { ms = 0; }
        if (ms > 5000) { ms = 5000; }
    }

    for (i = 0; i < n; i++) {
        if ((n > 1) && (ms > 0)) {
            rt_thread_mdelay(ms);
        }
        _tube_dbg_once();
    }
}
MSH_CMD_EXPORT_ALIAS(cmd_t_tube_dbg, t_tube_dbg, print ABZ/SPI/zero/tube angle: [n] [ms]);

/* ============================================================
 * 【2026-12-02】t_abs_cmp —— 只读对比 SPI 解算角 vs ABZ 累计角
 * ------------------------------------------------------------
 * 与 t_tube_dbg 的关键区别：**调用只读探针 abs_angle_probe()**，
 * 不改 abs_angle 内部状态、不置 last_err ⇒ 解算失败也不会触发
 * encoder_fault，可以在转动中无限次调用、不影响动作。
 *
 * 用法： t_abs_cmp          打印一次
 *        t_abs_cmp <n> <ms> 循环 n 次、间隔 ms
 *
 * 输出： [CMP2] spi=<x10> abz=<x10> diff=<x10> k=.. r1=.. r2=.. sc=../.. err=<名>
 *        spi/abz/diff 单位 0.1°；spi 为 127 表示本次解算失败（spi 无效）
 * ============================================================ */
/* ============================================================
 * 【2026-12-02】按"当前系统角度"反推三颗编码器**期望码值**，
 * 与**实测码值**逐通道对比。用来直观回答：
 *   "按齿比，此刻三颗应该读多少？实际读了多少？差多少？"
 *
 * 基准：g_tube_abs_x10（ABZ 累计出的当前筒角）
 *   abs_x10 = tube_abs - tube_off
 *   cnt     = abs_x10 反算成 dev1 计数
 *   dev1 期望 corr = cnt mod 4096
 *   dev2 期望 corr = cnt*55/56 mod 4096
 *   dev3 期望 corr = cnt*55/57 mod 4096
 * 再把 corr 还原成 raw（dev2/dev3 反向 + 加基准）便于与原始读数对照。
 * ============================================================ */
#define ABS_FULL_CNT   4096

static int32_t _pred_mod(int32_t cnt, int32_t num, int32_t den)
{
    int64_t v;
    int32_t m;

    if (den == 0) { return 0; }
    v = ((int64_t)cnt * (int64_t)num) / (int64_t)den;   /* 与 predict_raw 同样截断 */
    m = (int32_t)(v % ABS_FULL_CNT);
    if (m < 0) { m += ABS_FULL_CNT; }
    return m;
}

static int32_t _wrapdiff(int32_t a, int32_t b)
{
    int32_t d = (a - b) % ABS_FULL_CNT;
    if (d > ABS_FULL_CNT / 2)  { d -= ABS_FULL_CNT; }
    if (d < -ABS_FULL_CNT / 2) { d += ABS_FULL_CNT; }
    return d;
}


static abs_angle_probe_t s_cmp_pb;        /* 本次只读解算结果 */
static int32_t s_tab_enc0   = 0;
static int32_t s_tab_moved  = 0;
static uint8_t s_tab_moving = 0U;

static void abs_enc_cmp_table(void)
{
    const mech_rt_t *rt;
    const char *cnt_src = "?";
    int32_t enc_dbg = 0;
    uint16_t zero[3] = { 0U, 0U, 0U };
    uint16_t zvalid = 0U;
    int32_t  tube_off = 0;
    uint8_t  tube_valid = 0U;
    int32_t  tube_abs, abs_x10, cnt, k, abs_mdeg;
    int32_t  cexp[3], craw[3], diff[3], diff_x10000[3];
    uint16_t raw[3];
    int32_t  cnt_per_deg1 = 0;      /* dev1 每筒角度的计数 */
    int32_t  guard = 36;
    int32_t  r1, r2;

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }

    rt = mech_get_rt();
    if ((rt == RT_NULL) || (g_mech.is_loaded == 0U)) {
        rt_kprintf("[TAB] mech not loaded\n");
        return;
    }

    /* 【2026-12-02】运动检测：SPI 三颗与 ABZ 计数不是同一瞬间采的，
     * 运动中会引入 (时间差 x 转速) 的假误差（350rpm 时 1ms = 24 counts）。
     * 这里在读数前后各取一次 ABZ 计数，差值大就明确告警。 */
    {
        int32_t e0 = hw_encoder_get_count();

        s_tab_enc0 = e0;
    }

    zvalid = (sys_param_get_enc_zero(zero) != 0U) ? 1U : 0U;
    (void)param_store_abs_tube_offset_load(&tube_off, &tube_valid);

    raw[0] = KTH78_ReadAngle(KTH7812_DEV_41);
    raw[1] = KTH78_ReadAngle(KTH7812_DEV_42);
    raw[2] = KTH78_ReadAngle(KTH7812_DEV_43);

    {
        int32_t e1 = hw_encoder_get_count();
        int32_t mv = e1 - s_tab_enc0;

        s_tab_moved = mv;
        s_tab_moving = ((mv > 20) || (mv < -20)) ? 1U : 0U;
    }

    tube_abs = g_tube_abs_x10;
    abs_x10  = tube_abs - ((tube_valid != 0U) ? tube_off : 0);

    /* ------------------------------------------------------------
     * 参考计数 cnt 的来源：
     *   优先用"精确锚点"：cnt = anchor_cnt + (enc_now - anchor_enc)
     *     enc 来自 hw_encoder_get_count()，精度 1 count，
     *     完全没有 0.1deg 量化误差（1 个 x10 = 1228.8 counts）。
     *   锚点由一次成功的只读 probe 建立，之后跨任意位置都精确。
     *   没有锚点时退回 x10 反算，并明确标注 coarse。
     * ------------------------------------------------------------ */
    if (rt->out_md_num == 0U) {
        rt_kprintf("[TAB] bad out_md_num\n");
        return;
    }
    {
        int32_t enc_now = hw_encoder_get_count();

        /* 先做一次只读解算：它给出的 cnt 是精确的（dev1 计数），
         * 用它建立"解算计数 <-> ABZ 计数"的固定偏移（锚点）。 */
        (void)abs_angle_probe(&s_cmp_pb);

        if ((g_cmp_anchor_ok == 0U) && (s_cmp_pb.err == ABS_ANGLE_OK)) {
            g_cmp_anchor_cnt = s_cmp_pb.cnt;
            g_cmp_anchor_enc = enc_now;
            g_cmp_anchor_ok  = 1U;
            rt_kprintf(" [TAB] anchor established: cnt=%ld enc=%ld\n",
                       (long)g_cmp_anchor_cnt, (long)g_cmp_anchor_enc);
        }

        if (g_cmp_anchor_ok != 0U) {
            cnt     = g_cmp_anchor_cnt + (enc_now - g_cmp_anchor_enc);
            cnt_src = "anchor(1cnt)";
        } else {
            abs_mdeg = abs_x10 * 100;
            cnt = (int32_t)(((int64_t)abs_mdeg * (int64_t)rt->out_md_den) / (int64_t)rt->out_md_num);
            cnt_src = "coarse(0.1deg)";
        }
        enc_dbg = enc_now;
    }
    k   = (cnt >= 0) ? (cnt / ABS_FULL_CNT) : ((cnt - ABS_FULL_CNT + 1) / ABS_FULL_CNT);

    /* 每筒角度的 dev1 计数 = 1000 * den/num（mdeg 基准） */
    cnt_per_deg1 = (int32_t)((1000LL * (int64_t)rt->out_md_den) / (int64_t)rt->out_md_num);

    /* 期望 corr（与解算器同一约定：dev2/dev3 已翻向） */
    cexp[0] = _pred_mod(cnt, 1, 1);
    cexp[1] = _pred_mod(cnt, (int32_t)rt->z01_p_num, (int32_t)rt->z01_p_den);
    cexp[2] = _pred_mod(cnt, (int32_t)rt->z02_p_num, (int32_t)rt->z02_p_den);

    /* 实测 corr：减基准，dev2/dev3 翻向 */
    craw[0] = (zvalid != 0U) ? (((int32_t)raw[0] - (int32_t)zero[0] + ABS_FULL_CNT) % ABS_FULL_CNT)
                             : (int32_t)raw[0];
    craw[1] = (zvalid != 0U) ? (((int32_t)raw[1] - (int32_t)zero[1] + ABS_FULL_CNT) % ABS_FULL_CNT)
                             : (int32_t)raw[1];
    craw[2] = (zvalid != 0U) ? (((int32_t)raw[2] - (int32_t)zero[2] + ABS_FULL_CNT) % ABS_FULL_CNT)
                             : (int32_t)raw[2];
    craw[1] = (ABS_FULL_CNT - craw[1]) % ABS_FULL_CNT;
    craw[2] = (ABS_FULL_CNT - craw[2]) % ABS_FULL_CNT;

    diff[0] = _wrapdiff(craw[0], cexp[0]);
    diff[1] = _wrapdiff(craw[1], cexp[1]);
    diff[2] = _wrapdiff(craw[2], cexp[2]);

    /* 差值折算成筒角（单位 0.0001 度 = x10000） */
    /* 每筒角度该通道的计数：dev1 基准 × (55/56) 或 (55/57) */
    {
        int64_t per_deg[3];

        per_deg[0] = (int64_t)cnt_per_deg1;
        per_deg[1] = ((int64_t)cnt_per_deg1 * (int64_t)rt->z01_p_num) / (int64_t)rt->z01_p_den;
        per_deg[2] = ((int64_t)cnt_per_deg1 * (int64_t)rt->z02_p_num) / (int64_t)rt->z02_p_den;

        for (int i = 0; i < 3; i++) {
            diff_x10000[i] = (per_deg[i] != 0)
                ? (int32_t)(((int64_t)diff[i] * 10000) / per_deg[i]) : 0;
        }
    }

    r1 = diff[1];
    r2 = diff[2];

    rt_kprintf("\n");
    rt_kprintf("====== SPI expected vs actual ======\n");
    if (s_tab_moving != 0U) {
        rt_kprintf(" *** AXIS MOVING (delta=%ld cnt in a few us) -> DATA NOT RELIABLE ***\n",
                   (long)s_tab_moved);
        rt_kprintf(" *** stop the motor, then run t_abs_cmp again ***\n");
    } else {
        rt_kprintf(" axis still (delta=%ld cnt)\n", (long)s_tab_moved);
    }
    rt_kprintf(" tube_abs(ABZ) = %ld x10 (%s%ld.%02ld deg)%s\n",
               (long)tube_abs, (tube_abs < 0) ? "-" : "",
               (long)((tube_abs < 0 ? -tube_abs : tube_abs) / 10),
               (long)((tube_abs < 0 ? -tube_abs : tube_abs) % 10) * 10,
               (tube_valid != 0U) ? "" : " [tube_off INVALID]");
    rt_kprintf(" tube_off = %ld   abs_x10 = %ld\n", (long)tube_off, (long)abs_x10);
    rt_kprintf(" tube_cnt(count domain) = %ld\n", (long)abs_tube_get_cnt());
    rt_kprintf(" cnt = %ld   k = %ld   (k range %ld..%ld)  ref=%s\n",
               (long)cnt, (long)k, (long)rt->k_min, (long)rt->k_max, cnt_src);
    rt_kprintf(" enc_count = %ld\n", (long)enc_dbg);
    rt_kprintf(" enc_zero = %u/%u/%u (valid=%u)\n",
               (unsigned)zero[0], (unsigned)zero[1], (unsigned)zero[2], (unsigned)zvalid);
    rt_kprintf(" ----------------------------------------------------------\n");
    rt_kprintf(" chan      raw_act raw_exp corr_act corr_exp  diff  diff_1e-4deg\n");

    {
        const char *nm[3] = { "dev1(55T)", "dev2(56T)", "dev3(57T)" };
        int i;

        for (i = 0; i < 3; i++) {
            int32_t eraw;

            if (i == 0) {
                eraw = (zvalid != 0U) ? (((int32_t)zero[0] + cexp[0]) % ABS_FULL_CNT) : cexp[0];
            } else {
                /* corr is mirrored, so raw = zero + (4096 - corr) */
                eraw = (zvalid != 0U)
                     ? (((int32_t)zero[i] + (ABS_FULL_CNT - cexp[i])) % ABS_FULL_CNT)
                     : ((ABS_FULL_CNT - cexp[i]) % ABS_FULL_CNT);
            }
            if (i == 1) {
                r1 = diff[1];
            }
            if (i == 2) {
                r2 = diff[2];
            }
            rt_kprintf(" %-9s %7u %7ld %8ld %8ld %+5ld %+8ld\n",
                       nm[i], (unsigned)raw[i], (long)eraw,
                       (long)craw[i], (long)cexp[i],
                       (long)diff[i], (long)diff_x10000[i]);
        }
    }

    rt_kprintf(" ----------------------------------------------------------\n");
    rt_kprintf(" check: |r1|=%ld |r2|=%ld  best=%ld second=%ld  ->  %s\n",
               (long)(r1 < 0 ? -r1 : r1), (long)(r2 < 0 ? -r2 : r2),
               (long)s_cmp_pb.score, (long)s_cmp_pb.second,
               (s_cmp_pb.err == ABS_ANGLE_OK)
                   ? "OK (unique within margin)" : abs_angle_err_name(s_cmp_pb.err));
    rt_kprintf(" note: diff_1e-4deg is the tube-angle error, 1 cnt(dev3) ~= 0.84e-4 deg\n");

    /* ---- CHK：本次解算的 cnt 与 ABZ 推算的 cnt 是否一致 ----
     * spi_cnt 来自刚刚的只读解算（独立于锚点）
     * cnt     来自锚点 + ABZ 计数增量
     * d = spi_cnt - cnt 就是两者的偏差；drift 是相对首次的漂移。 */
    if (s_cmp_pb.err == ABS_ANGLE_OK) {
        int32_t d = s_cmp_pb.cnt - cnt;

        if (g_cmp_anchor_d0_ok == 0U) {
            g_cmp_anchor_d0    = d;
            g_cmp_anchor_d0_ok = 1U;
        }
        rt_kprintf(" [CHK] spi_cnt=%ld abz_cnt=%ld d=%ld (drift=%ld)\n",
                   (long)s_cmp_pb.cnt, (long)cnt, (long)d,
                   (long)(d - g_cmp_anchor_d0));
    } else {
        rt_kprintf(" [CHK] probe failed (%s)\n", abs_angle_err_name(s_cmp_pb.err));
    }
    rt_kprintf("===================================\n\n");
}

static void cmd_t_abs_cmp(int argc, char **argv)
{
    if (argc < 2) {
        abs_enc_cmp_table();
        return;
    }
    int32_t n  = 1;
    int32_t ms = 0;
    int32_t i;
    int32_t tube_off = 0;
    uint8_t tube_valid = 0U;

    if (argc >= 2) { n  = (int32_t)atoi(argv[1]); if (n  <= 0) { n  = 1; } if (n > 1000) { n = 1000; } }
    if (argc >= 3) { ms = (int32_t)atoi(argv[2]); if (ms <  0) { ms = 0; } if (ms > 5000) { ms = 5000; } }

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }
    (void)param_store_abs_tube_offset_load(&tube_off, &tube_valid);

    for (i = 0; i < n; i++) {
        abs_angle_probe_t pb;
        int32_t spi = 0;
        int32_t abz = g_tube_abs_x10;
        int32_t diff;

        if ((n > 1) && (ms > 0)) {
            rt_thread_mdelay(ms);
        }

        (void)abs_angle_probe(&pb);
        if (pb.err == ABS_ANGLE_OK) {
            /* mdeg -> x10，再叠加 tube_off */
            spi = ((pb.mdeg >= 0) ? ((pb.mdeg + 50) / 100) : (-((-pb.mdeg + 50) / 100)));
            spi += (tube_valid != 0U) ? tube_off : 0;
            diff = spi - abz;
            rt_kprintf("[CMP2] spi=%ld abz=%ld diff=%ld k=%ld r1=%ld r2=%ld sc=%ld/%ld err=OK\n",
                       (long)spi, (long)abz, (long)diff, (long)pb.best_k,
                       (long)pb.r1, (long)pb.r2, (long)pb.score, (long)pb.second);
        } else {
            rt_kprintf("[CMP2] spi=NA  abz=%ld k=%ld r1=%ld r2=%ld sc=%ld/%ld err=%s\n",
                       (long)abz, (long)pb.best_k,
                       (long)pb.r1, (long)pb.r2, (long)pb.score, (long)pb.second,
                       abs_angle_err_name(pb.err));
        }
    }
}
MSH_CMD_EXPORT_ALIAS(cmd_t_abs_cmp, t_abs_cmp, read-only compare SPI abs angle vs ABZ angle: [n] [ms]);

/* ============================================================
 * t_enc_zero : print the stored 0-degree baseline of dev1/dev2/dev3
 *   These are the raw codes (0..4095) captured at calibration time;
 *   every solve subtracts them before applying the gear ratio.
 * ============================================================ */
static void cmd_t_enc_zero(int argc, char **argv)
{
    uint16_t zero[3] = { 0U, 0U, 0U };
    uint8_t  valid;
    uint16_t r1, r2, r3;

    (void)argc;
    (void)argv;

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }

    valid = (sys_param_get_enc_zero(zero) != 0U) ? 1U : 0U;

    rt_kprintf("====== encoder zero baseline ======\n");
    if (valid == 0U) {
        rt_kprintf(" NOT CALIBRATED (enc_zero_valid = 0)\n");
        rt_kprintf(" all three baselines are 0, ratio solve will fail\n");
        rt_kprintf(" run calibration: short-press calib key, or t_ratio_ref flow\n");
        rt_kprintf("===================================\n");
        return;
    }

    r1 = KTH78_ReadAngle(KTH7812_DEV_41);
    r2 = KTH78_ReadAngle(KTH7812_DEV_42);
    r3 = KTH78_ReadAngle(KTH7812_DEV_43);

    rt_kprintf(" dev1(55T) zero = %4u   now = %4u\n", (unsigned)zero[0], (unsigned)r1);
    rt_kprintf(" dev2(56T) zero = %4u   now = %4u\n", (unsigned)zero[1], (unsigned)r2);
    rt_kprintf(" dev3(57T) zero = %4u   now = %4u\n", (unsigned)zero[2], (unsigned)r3);
    rt_kprintf(" valid = 1   range = 0..4095\n");
    rt_kprintf("===================================\n");
}
MSH_CMD_EXPORT_ALIAS(cmd_t_enc_zero, t_enc_zero, print dev1/dev2/dev3 zero baseline (0..4095));

/* ============================================================
 * t_abs_cmp_29 : automatic sweep for ratio calibration
 * ------------------------------------------------------------
 * Drives the motor with the position loop (mode 10) through a
 * series of revolution targets, waits until in-position, then
 * samples and prints ONE line per point (easy to paste to Excel).
 *
 *   t_abs_cmp_29                 default: 0 .. -57 step -2  (29 points)
 *   t_abs_cmp_29 <start> <end> <step>
 *
 * Notes:
 *   - |rev| must stay <= 300 (mechanical safety clamp)
 *   - each move waits g_pos_in_pos and a settle delay, timeout 20 s
 *   - mode returns to IDLE at the end
 * ============================================================ */
#define SWEEP_MAX_REV      300
#define SWEEP_TIMEOUT_MS   20000
#define SWEEP_SETTLE_MS    800

static int32_t sweep_abs32(int32_t v) { return (v < 0) ? -v : v; }

static uint8_t sweep_move_to(int32_t rev)
{
    uint32_t t0;

    if (rev > SWEEP_MAX_REV)   { rev = SWEEP_MAX_REV; }
    if (rev < -SWEEP_MAX_REV)  { rev = -SWEEP_MAX_REV; }

    g_pos_target_rev = (float)rev * CFG_FOC_POS_SIGN;

    /* ---- 1. 先等"到位置"标志清零 ------------------------------------
     * g_pos_in_pos 是电平量：上一段的 1 会保持到位置环下一拍才刷新。
     * 以前直接等它变 1，结果新目标刚下发就立刻返回 ——
     * 电机只走了 5 圈就采样（实测 k=-60/-100/-140 都是这样）。
     * 必须先等它掉 0，确认新目标已被接受。 */
    t0 = rt_tick_get();
    while ((rt_tick_get() - t0) < rt_tick_from_millisecond(500U)) {
        if (g_pos_in_pos == 0U) {
            break;
        }
        rt_thread_mdelay(5);
    }

    /* ---- 2. 再等到位：in_pos && |误差| < 0.10 rev && |速度| < 5 rpm ----
     * 只看 in_pos 不够：位置环死区 db=0.50 rev（2048 cnt），
     * 允许停在离目标半个电机圈的位置。 */
    t0 = rt_tick_get();
    while ((rt_tick_get() - t0) < rt_tick_from_millisecond(SWEEP_TIMEOUT_MS)) {
        float e = g_pos_err_rev;
        float v = g_pos_cmd_rpm;

        if (e < 0.0f) { e = -e; }
        if (v < 0.0f) { v = -v; }

        /* 误差门限必须略大于位置环死区（g_pos_deadband_rev 默认 0.50 rev）：
         * 环进入死区就停止驱动，永远不可能把误差压到 0.10 rev 以下，
         * 用 0.10 当条件会一直等到超时（实测 k=-20 卡死 20 s）。 */
        if ((g_pos_in_pos != 0U) && (e < 0.60f) && (v < 5.0f)) {
            rt_thread_mdelay(SWEEP_SETTLE_MS);
            return 1U;
        }
        rt_thread_mdelay(20);
    }
    return 0U;
}

/* ============================================================
 * 【2026-12-03】齿比拟合 t_ratio_fit
 * ------------------------------------------------------------
 * 原理：ABZ 计数 N 给出"电机转了多少圈"（绝对、不回绕），
 *       三颗 SPI 只给相位（mod 4096）。于是对候选比值 R：
 *         pred = trunc(N * R) mod 4096
 *         res  = wrap(实测相位 - pred - b)     b = 常数相位（自由参数）
 *       遍历 R 使 Σ|res| 最小 → 真实等效比值。
 *
 * 优点：完全不需要"两次调用之间位移 < 半圈"的限制，
 *       相差几百圈的样本可以一起拟合。
 * ============================================================ */
#define RATIO_FIT_MAX      64
#define RATIO_FIT_SPAN     0.0020      /* 在名义比值 ±0.002 内搜索 */
#define RATIO_FIT_STEP     2e-6        /* 搜索步长（≈0.008 码/圈） */

static struct {
    int32_t  n;
    uint16_t raw1;
    uint16_t raw2;
    uint16_t raw3;
} s_rf[RATIO_FIT_MAX];
static uint8_t s_rf_cnt = 0U;

static int32_t _m4096(int32_t v)
{
    int32_t m = v % 4096;
    return (m < 0) ? (m + 4096) : m;
}

static void ratio_fit_add(int32_t n, uint16_t r1, uint16_t r2, uint16_t r3)
{
    if (s_rf_cnt >= RATIO_FIT_MAX) {
        return;
    }
    s_rf[s_rf_cnt].n    = n;
    s_rf[s_rf_cnt].raw1 = r1;
    s_rf[s_rf_cnt].raw2 = r2;
    s_rf[s_rf_cnt].raw3 = r3;
    s_rf_cnt++;
}

/* 连分数求最佳有理逼近（分母 <= maxden） */
static void best_rational(double x, int32_t maxden, int32_t *pn, int32_t *qd)
{
    int64_t h0 = 0, h1 = 1, k0 = 1, k1 = 0;
    double  b  = x;
    int     i;

    for (i = 0; i < 64; i++) {
        int32_t a  = (int32_t)b;
        int64_t h2 = (int64_t)a * h1 + h0;
        int64_t k2 = (int64_t)a * k1 + k0;

        if ((k2 > maxden) || (k2 <= 0) || (h2 > 65535)) {
            break;
        }
        h0 = h1; h1 = h2;
        k0 = k1; k1 = k2;

        {
            double frac = b - (double)a;
            if (frac < 1e-12) { break; }
            b = 1.0 / frac;
            if (b > 1e12) { break; }
        }
    }
    *pn = (int32_t)h1;
    *qd = (int32_t)k1;
}

/* 用候选比值 R 计算某通道的 Σ|残差|（b 取第一样本的残差） */
static double ratio_score(double R, int ch, const uint16_t *zero)
{
    double  sum = 0.0;
    int     b   = 0;
    uint8_t i;

    for (i = 0U; i < s_rf_cnt; i++) {
        uint16_t raw = (ch == 2) ? s_rf[i].raw2 : s_rf[i].raw3;
        int32_t  z   = (ch == 2) ? (int32_t)zero[1] : (int32_t)zero[2];
        int32_t  c   = _m4096((int32_t)raw - z);
        int32_t  pred, res;

        c = (4096 - c) % 4096;                       /* dev2/dev3 翻向 */
        pred = _m4096((int32_t)fmod((double)s_rf[i].n * R, 4096.0));
        res  = _wrapdiff(c, pred);

        if (i == 0U) {
            b   = res;
            sum += 0.0;
        } else {
            sum += (double)(( _wrapdiff(res, b) < 0) ? -_wrapdiff(res, b) : _wrapdiff(res, b));
        }
    }
    return sum;
}

static void ratio_fit_report(int ch, double R0)
{
    const char *name = (ch == 2) ? "dev2 (56T)" : "dev3 (57T)";
    double bestR = R0, bestS = 1e30, s;
    double step;
    int    i;
    uint16_t zero[3] = { 0U, 0U, 0U };
    int32_t  pn = 0, qd = 1;
    double   rms_before, rms_after;

    (void)sys_param_get_enc_zero(zero);

    for (i = -(int)(RATIO_FIT_SPAN / RATIO_FIT_STEP); i <= (int)(RATIO_FIT_SPAN / RATIO_FIT_STEP); i++) {
        double R = R0 + (double)i * RATIO_FIT_STEP;

        s = ratio_score(R, ch, zero);
        if (s < bestS) {
            bestS = s;
            bestR = R;
        }
    }

    rms_before = ratio_score(R0, ch, zero)   / ((s_rf_cnt > 1U) ? (double)(s_rf_cnt - 1U) : 1.0);
    rms_after  = bestS                        / ((s_rf_cnt > 1U) ? (double)(s_rf_cnt - 1U) : 1.0);

    best_rational(bestR, 65535, &pn, &qd);

    rt_kprintf(" %s\n", name);
    rt_kprintf("   fitted R = %ld.%09ld   (nominal %ld.%09ld)\n",
               (long)(int64_t)bestR,
               (long)(int64_t)((bestR - (double)(int64_t)bestR) * 1e9 + 0.5),
               (long)(int64_t)R0,
               (long)(int64_t)((R0 - (double)(int64_t)R0) * 1e9 + 0.5));
    rt_kprintf("   delta    = %+ld e-9\n",
               (long)((bestR - R0) * 1e9));
    rt_kprintf("   mean|res| = %ld.%01ld cnt (before) -> %ld.%01ld cnt (after)\n",
               (long)(int64_t)rms_before, (long)((rms_before - (double)(int64_t)rms_before) * 10 + 0.5),
               (long)(int64_t)rms_after,  (long)((rms_after  - (double)(int64_t)rms_after)  * 10 + 0.5));
    rt_kprintf("   integer ratio = %ld / %ld\n", (long)pn, (long)qd);
    (void)step;
}

static void cmd_t_ratio_fit(int argc, char **argv)
{
    const mech_rt_t *rt = mech_get_rt();
    uint16_t raw[3];

    if ((argc >= 2) && (strcmp(argv[1], "clear") == 0)) {
        s_rf_cnt = 0U;
        rt_kprintf("[FIT] buffer cleared\n");
        return;
    }

    if ((argc >= 2) && (strcmp(argv[1], "add") == 0)) {
        raw[0] = KTH78_ReadAngle(KTH7812_DEV_41);
        raw[1] = KTH78_ReadAngle(KTH7812_DEV_42);
        raw[2] = KTH78_ReadAngle(KTH7812_DEV_43);
        ratio_fit_add(hw_encoder_get_count(), raw[0], raw[1], raw[2]);
        rt_kprintf("[FIT] sample %u added: n=%ld raw=%u/%u/%u\n",
                   (unsigned)s_rf_cnt, (long)hw_encoder_get_count(),
                   (unsigned)raw[0], (unsigned)raw[1], (unsigned)raw[2]);
        return;
    }

    if (s_rf_cnt < 3U) {
        rt_kprintf("[FIT] need >=3 samples (now %u). run t_abs_cmp_29 first.\n",
                   (unsigned)s_rf_cnt);
        return;
    }
    if (rt == RT_NULL) {
        rt_kprintf("[FIT] mech not loaded\n");
        return;
    }

    rt_kprintf("====== gear ratio fit ======\n");
    rt_kprintf(" samples = %u   n = %ld .. %ld (span %ld rev)\n",
               (unsigned)s_rf_cnt, (long)s_rf[0].n, (long)s_rf[s_rf_cnt - 1U].n,
               (long)((s_rf[s_rf_cnt - 1U].n - s_rf[0].n) / 4096));
    ratio_fit_report(2, (double)rt->z01_p_num / (double)rt->z01_p_den);
    ratio_fit_report(3, (double)rt->z02_p_num / (double)rt->z02_p_den);
    rt_kprintf("============================\n");
}
MSH_CMD_EXPORT_ALIAS(cmd_t_ratio_fit, t_ratio_fit, fit real gear ratio from samples [add|clear]);

/* ---- 独立线程跑扫描：msh 全程可响应，随时 t_sweep_stop ---- */
static struct rt_thread s_sweep_thread;
static rt_uint8_t s_sweep_stack[1536] __attribute__((aligned(8)));
static volatile uint8_t g_sweep_run   = 0U;
static volatile uint8_t g_sweep_abort = 0U;
static int32_t s_sweep_k0 = 0, s_sweep_k1 = -57, s_sweep_step = -2;

static void sweep_thread_entry(void *parameter)
{
    int32_t k_start = s_sweep_k0;
    int32_t k_end   = s_sweep_k1;
    int32_t step    = s_sweep_step;
    int32_t k;
    int32_t n = 0;

    s_rf_cnt = 0U;      /* 新一轮扫描清空拟合样本 */

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }

    if (Foc_Run_GetMode() != FOC_RUN_POSITION) {
        Foc_Run_SetMode(FOC_RUN_POSITION);
    }
    if (Foc_Run_GetMode() != FOC_RUN_POSITION) {
        rt_kprintf("[SWEEP] cannot enter POSITION mode (now %d)\n",
                   (int)Foc_Run_LegacyId(Foc_Run_GetMode()));
        return;
    }

    rt_kprintf("[SWEEP] start=%ld end=%ld step=%ld\n",
               (long)k_start, (long)k_end, (long)step);
    rt_kprintf("idx   k       cnt          enc      r1    r2    d   drift  err\n");

    for (k = k_start; ; k += step) {
        abs_angle_probe_t pb;

        if (g_sweep_abort != 0U) {
            rt_kprintf("[SWEEP] aborted at k=%ld\n", (long)k);
            break;
        }
        int32_t enc, cnt, d;
        int32_t r1 = 0, r2 = 0;
        int32_t tube_off = 0;
        uint8_t tube_valid = 0U;
        uint16_t raw[3];

        if (sweep_move_to(k) == 0U) {
            rt_kprintf("[SWEEP] k=%ld timeout, abort\n", (long)k);
            break;
        }

        enc = hw_encoder_get_count();
        raw[0] = KTH78_ReadAngle(KTH7812_DEV_41);
        raw[1] = KTH78_ReadAngle(KTH7812_DEV_42);
        raw[2] = KTH78_ReadAngle(KTH7812_DEV_43);

        (void)abs_angle_probe(&pb);
        (void)param_store_abs_tube_offset_load(&tube_off, &tube_valid);

        if ((g_cmp_anchor_ok == 0U) && (pb.err == ABS_ANGLE_OK)) {
            g_cmp_anchor_cnt = pb.cnt;
            g_cmp_anchor_enc = enc;
            g_cmp_anchor_ok  = 1U;
        }

        cnt = (g_cmp_anchor_ok != 0U) ? (g_cmp_anchor_cnt + (enc - g_cmp_anchor_enc)) : pb.cnt;

          /* 自动收一个齿比拟合样本（t_ratio_fit 用） */
          ratio_fit_add(enc, raw[0], raw[1], raw[2]);
        d   = (pb.err == ABS_ANGLE_OK) ? (pb.cnt - cnt) : 0;
        if (g_cmp_anchor_d0_ok == 0U) {
            g_cmp_anchor_d0    = d;
            g_cmp_anchor_d0_ok = 1U;
        }

        /* 【2026-12-03 修正】r1/r2 必须在 **ABZ 位置(cnt)** 上算。
         * probe 一旦跳到别名（±56 圈），它给的残差对应别名位置，
         * 用它拟合齿比会得到完全错误的数据。
         * 这里按 cnt 反算期望值，diff = 实际 − 期望。 */
        {
            const mech_rt_t *rt2 = mech_get_rt();
            uint16_t zero3[3] = { 0U, 0U, 0U };
            uint8_t  zvalid;
            int32_t  c2, c3, p2, p3;

            zvalid = (sys_param_get_enc_zero(zero3) != 0U) ? 1U : 0U;

            c2 = (zvalid != 0U) ? (((int32_t)raw[1] - (int32_t)zero3[1] + 4096) % 4096)
                                : (int32_t)raw[1];
            c3 = (zvalid != 0U) ? (((int32_t)raw[2] - (int32_t)zero3[2] + 4096) % 4096)
                                : (int32_t)raw[2];
            c2 = (4096 - c2) % 4096;
            c3 = (4096 - c3) % 4096;

            if (rt2 != RT_NULL) {
                p2 = _pred_mod(cnt, (int32_t)rt2->z01_p_num, (int32_t)rt2->z01_p_den);
                p3 = _pred_mod(cnt, (int32_t)rt2->z02_p_num, (int32_t)rt2->z02_p_den);
                r1 = _wrapdiff(c2, p2);
                r2 = _wrapdiff(c3, p3);
            }
        }
        (void)pb;

        {
            const char *tag = abs_angle_err_name(pb.err);

            /* |d| 接近 4096 的整数倍 => 解算落到了别名圈（dev2 周期 56 圈） */
            if ((pb.err == ABS_ANGLE_OK) &&
                ((d >= 2048) || (d <= -2048))) {
                tag = "ALIAS!";
            }
            rt_kprintf(" %3ld %5ld %11ld %11ld  %+4ld %+4ld %+7ld %+7ld  %s\n",
                       (long)n, (long)k, (long)cnt, (long)enc,
                       (long)r1, (long)r2, (long)d, (long)(d - g_cmp_anchor_d0),
                       tag);
        }
        (void)raw;
        (void)tube_off;
        (void)tube_valid;
        n++;

        if (k == k_end) {
            break;
        }
        if (((step > 0) && (k + step > k_end)) || ((step < 0) && (k + step < k_end))) {
            break;
        }
    }

    Foc_Run_SetMode(FOC_RUN_IDLE);
    rt_kprintf("[SWEEP] done, %ld points (%u samples for t_ratio_fit)\n",
               (long)n, (unsigned)s_rf_cnt);
    g_sweep_run = 0U;
}

static void cmd_t_abs_cmp_29(int argc, char **argv)
{
    if (g_sweep_run != 0U) {
        rt_kprintf("[SWEEP] already running, use t_sweep_stop first\n");
        return;
    }
    s_sweep_k0   = (argc >= 2) ? (int32_t)atoi(argv[1]) : 0;
    s_sweep_k1   = (argc >= 3) ? (int32_t)atoi(argv[2]) : -57;
    s_sweep_step = (argc >= 4) ? (int32_t)atoi(argv[3]) : -2;
    if (s_sweep_step == 0) { s_sweep_step = -2; }
    if ((s_sweep_step > 0) && (s_sweep_k1 < s_sweep_k0)) { s_sweep_step = -s_sweep_step; }
    if ((s_sweep_step < 0) && (s_sweep_k1 > s_sweep_k0)) { s_sweep_step = -s_sweep_step; }

    g_sweep_abort = 0U;
    g_sweep_run   = 1U;

    if (rt_thread_init(&s_sweep_thread, "sweep", sweep_thread_entry, RT_NULL,
                       &s_sweep_stack[0], sizeof(s_sweep_stack),
                       11, 10) != RT_EOK) {
        g_sweep_run = 0U;
        rt_kprintf("[SWEEP] thread init failed\n");
        return;
    }
    rt_thread_startup(&s_sweep_thread);
    rt_kprintf("[SWEEP] started in background thread, msh stays responsive\n");
}
MSH_CMD_EXPORT_ALIAS(cmd_t_abs_cmp_29, t_abs_cmp_29, auto sweep move/wait/sample [start] [end] [step]);

static void cmd_t_sweep_stop(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    if (g_sweep_run == 0U) {
        rt_kprintf("[SWEEP] not running\n");
        return;
    }
    g_sweep_abort = 1U;
    rt_kprintf("[SWEEP] abort requested\n");
}
MSH_CMD_EXPORT_ALIAS(cmd_t_sweep_stop, t_sweep_stop, abort the running sweep);

/* ============================================================
 * 【TEMP-RATIO / 2026-12-02】齿比实测：停机点位采集
 * ------------------------------------------------------------
 * t_ratio_ref           建立参考点（清零累计、记录三颗 raw 与电机计数）
 * t_ratio               打印自参考点以来的：
 *                         dA          电机累计圈数（g_enc_count，单调）
 *                         raw B/C/D   三颗原始值
 *                         dB/dC/dD    三颗累计增量（每次调用间 wrap_diff 解绕）
 *                         ratio_x10000 实测比值 B/A、C/A、D/A
 *                         r1/r2/score  名义齿比 55:56:57 的残差（只读探针）
 *                         spi/abz      两个筒角（0.1°）
 * t_ratio brief         单行紧凑输出（便于抄表）
 *
 * ⚠ 两次调用之间，三颗各自转过必须 < 半个编码器圈（±2048 counts），
 *   否则 wrap_diff 会跨圈解错。超过 1500 会打 WARN。
 *   电机 0.5 圈 ≈ 筒 0.167°，密集测时请按此步长走。
 * 验证完把 ABS_RATIO_TEST_ENABLE 改 0 即整块失效。
 * ============================================================ */
#if ABS_RATIO_TEST_ENABLE

#define RATIO_EXPECT_B  10000   /* B/A = 1.0000 */
#define RATIO_EXPECT_C   9821   /* C/A = 55/56 */
#define RATIO_EXPECT_D   9649   /* D/A = 55/57 */

static int32_t  s_rt_a0   = 0;      /* 参考点电机计数 */
static uint16_t s_rt_b0   = 0U;
static uint16_t s_rt_c0   = 0U;
static uint16_t s_rt_d0   = 0U;
static uint16_t s_rt_last_b = 0U;
static uint16_t s_rt_last_c = 0U;
static uint16_t s_rt_last_d = 0U;
static int32_t  s_rt_acc_b = 0;     /* 累计增量（counts） */
static int32_t  s_rt_acc_c = 0;
static int32_t  s_rt_acc_d = 0;
static uint8_t  s_rt_inited = 0U;

static void cmd_t_ratio_ref(int argc, char **argv)
{
    (void)argc; (void)argv;

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }

    s_rt_a0 = g_enc_count;
    s_rt_b0 = KTH78_ReadAngle(KTH7812_DEV_41);
    s_rt_c0 = KTH78_ReadAngle(KTH7812_DEV_42);
    s_rt_d0 = KTH78_ReadAngle(KTH7812_DEV_43);

    s_rt_last_b = s_rt_b0;
    s_rt_last_c = s_rt_c0;
    s_rt_last_d = s_rt_d0;
    s_rt_acc_b  = 0;
    s_rt_acc_c  = 0;
    s_rt_acc_d  = 0;
    s_rt_inited = 1U;

    rt_kprintf("[R] REF set: A=%ld  raw=%u/%u/%u\n",
               (long)s_rt_a0,
               (unsigned)s_rt_b0, (unsigned)s_rt_c0, (unsigned)s_rt_d0);
}
MSH_CMD_EXPORT_ALIAS(cmd_t_ratio_ref, t_ratio_ref, TEMP: set ratio test reference point);

static void cmd_t_ratio(int argc, char **argv)
{
    uint16_t rb, rc, rd;
    int32_t  db, dc, dd;
    int32_t  da_cnt, da_rev_x1000;
    int32_t  ratio_b = 0, ratio_c = 0, ratio_d = 0;
    abs_angle_probe_t pb;
    int32_t  tube_off = 0;
    uint8_t  tube_valid = 0U;
    int32_t  spi = 0;
    int32_t  abz;
    uint8_t  brief = 0U;

    if ((argc >= 2) && (strcmp(argv[1], "brief") == 0)) {
        brief = 1U;
    }

    if (s_mon.hw_ready == 0U) {
        abs_enc_monitor_hw_init();
    }
    if (s_rt_inited == 0U) {
        rt_kprintf("[R] no ref, auto set (same as t_ratio_ref)\n");
        cmd_t_ratio_ref(0, RT_NULL);
    }

    rb = KTH78_ReadAngle(KTH7812_DEV_41);
    rc = KTH78_ReadAngle(KTH7812_DEV_42);
    rd = KTH78_ReadAngle(KTH7812_DEV_43);

    db = abs_cal_wrap_diff((int32_t)rb, (int32_t)s_rt_last_b);
    dc = abs_cal_wrap_diff((int32_t)rc, (int32_t)s_rt_last_c);
    dd = abs_cal_wrap_diff((int32_t)rd, (int32_t)s_rt_last_d);

    if ((db > 1500) || (db < -1500) || (dc > 1500) || (dc < -1500) ||
        (dd > 1500) || (dd < -1500)) {
        rt_kprintf("[R] WARN: step too big (dB=%ld dC=%ld dD=%ld), ratio may be wrong\n",
                   (long)db, (long)dc, (long)dd);
    }

    s_rt_acc_b += db;
    s_rt_acc_c += dc;
    s_rt_acc_d += dd;
    s_rt_last_b = rb;
    s_rt_last_c = rc;
    s_rt_last_d = rd;

    da_cnt       = g_enc_count - s_rt_a0;
    da_rev_x1000 = (int32_t)(((int64_t)da_cnt * 1000) / CFG_ENCODER_CPR);

    if (da_cnt != 0) {
        ratio_b = (int32_t)(((int64_t)s_rt_acc_b * 10000) / da_cnt);
        ratio_c = (int32_t)(((int64_t)s_rt_acc_c * 10000) / da_cnt);
        ratio_d = (int32_t)(((int64_t)s_rt_acc_d * 10000) / da_cnt);
    }

    (void)param_store_abs_tube_offset_load(&tube_off, &tube_valid);
    (void)abs_angle_probe(&pb);
    abz = g_tube_abs_x10;
    if (pb.err == ABS_ANGLE_OK) {
        spi = ((pb.mdeg >= 0) ? ((pb.mdeg + 50) / 100) : (-((-pb.mdeg + 50) / 100)));
        spi += (tube_valid != 0U) ? tube_off : 0;
    }

    if (brief != 0U) {
        rt_kprintf("[R] dA=%ldcnt(%ld.%03ldrev) raw=%u/%u/%u dB/dC/dD=%ld/%ld/%ld "
                   "ratio=%ld/%ld/%ld r1/r2=%ld/%ld err=%s spi=%ld abz=%ld\n",
                   (long)da_cnt,
                   (long)(da_rev_x1000 / 1000), (long)(da_rev_x1000 % 1000),
                   (unsigned)rb, (unsigned)rc, (unsigned)rd,
                   (long)s_rt_acc_b, (long)s_rt_acc_c, (long)s_rt_acc_d,
                   (long)ratio_b, (long)ratio_c, (long)ratio_d,
                   (long)pb.r1, (long)pb.r2,
                   abs_angle_err_name(pb.err), (long)spi, (long)abz);
    } else {
        rt_kprintf("[R] dA = %ld cnt (%ld.%03ld rev of motor)\n",
                   (long)da_cnt, (long)(da_rev_x1000 / 1000), (long)(da_rev_x1000 % 1000));
        rt_kprintf("[R] raw= %u/%u/%u   dB/dC/dD(acc) = %ld/%ld/%ld cnt\n",
                   (unsigned)rb, (unsigned)rc, (unsigned)rd,
                   (long)s_rt_acc_b, (long)s_rt_acc_c, (long)s_rt_acc_d);
        rt_kprintf("[R] ratio(x10000) = B %ld / C %ld / D %ld   expect %d/%d/%d\n",
                   (long)ratio_b, (long)ratio_c, (long)ratio_d,
                   RATIO_EXPECT_B, RATIO_EXPECT_C, RATIO_EXPECT_D);
        rt_kprintf("[R] nominal residual: k=%ld r1=%ld r2=%ld sc=%ld/%ld err=%s\n",
                   (long)pb.best_k, (long)pb.r1, (long)pb.r2,
                   (long)pb.score, (long)pb.second, abs_angle_err_name(pb.err));
        rt_kprintf("[R] tube: spi=%ld abz=%ld diff=%ld (x10)\n",
                   (long)spi, (long)abz, (long)(spi - abz));
    }
}
MSH_CMD_EXPORT_ALIAS(cmd_t_ratio, t_ratio, TEMP: print ratio-test snapshot: [brief]);

#endif /* ABS_RATIO_TEST_ENABLE */

/* ============================================================
 * msh: t_mech_zero [sim|off]
 *   sim = 屏蔽 SPI 离线，按校准通过处理（不写 Flash）
 *   off = 退出模拟，恢复原 calib 标志
 * 正常校准（要求 SPI 在线）待下一阶段接入。
 * ============================================================ */
static void cmd_t_mech_zero(int argc, char **argv)
{
    if ((argc >= 2) && (strcmp(argv[1], "sim") == 0)) {
        abs_enc_monitor_set_sim(1U);
        rt_kprintf("[MZERO] sim: cal_state=NORMAL (RAM), SPI fault masked\n");
        rt_kprintf("[MZERO] bench order: t_axis zero -> t_mech_zero sim\n");
        return;
    }

    if ((argc >= 2) && (strcmp(argv[1], "off") == 0)) {
        abs_enc_monitor_set_sim(0U);
        rt_kprintf("[MZERO] sim off\n");
        return;
    }

    if (abs_enc_monitor_is_online() == 0U) {
        rt_kprintf("[MZERO] SPI offline; use 't_mech_zero sim' for bench\n");
        return;
    }

    rt_kprintf("[MZERO] normal calibration not implemented yet; use sim\n");
}
MSH_CMD_EXPORT_ALIAS(cmd_t_mech_zero, t_mech_zero, mech zero calibration);
