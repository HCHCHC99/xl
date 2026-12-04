/**
 *******************************************************************************
 * @file  foc_current_loop.c
 * @brief L6.5 电流闭环层实现（力矩模式，有感）
 *******************************************************************************
 */

#include "foc_current_loop.h"
#include "pid_ctrl.h"
#include "core/foc_feedback.h"
#include "cfg_motor.h"
#include "clarke_park.h"     /* ONE_DIV_SQRT3_F */
#include "foc_protect.h"     /* g_fp_state, FP_STATE_NORMAL */
#include "foc_control.h"     /* g_fc_id / g_fc_iq */
#include "cfg_foc_table.h"   /* FOC_CFG_PWM_FREQ */
#include "../../config/sys_config.h"   /* P3：保护参数慢区加载 */

#include <rtthread.h>

#include <math.h>
#include <stddef.h>

/* 20kHz ISR 热路径：Debug 构建是 -O0，闭环时单拍容易超时。只对本文件开 O2。 */
#pragma GCC optimize("O2")

/*=============================================================================
 * 在线可调参数定义（初值来自 .h 的 *_INIT 宏）
 *=============================================================================*/
volatile float    g_cl_ref_slew     = CL_REF_SLEW_INIT;
volatile float    g_cl_vq_slew      = CL_VQ_SLEW_INIT;
volatile float    g_cl_fb_alpha     = CL_FB_ALPHA_INIT;
volatile float    g_cl_iterm_max_watch = CL_ITERM_MAX_INIT;
volatile uint8_t  g_cl_ff_enable   = 0u;
volatile float    g_cl_ff_rs_ohm   = CL_FF_RS_OHM_INIT;
volatile float    g_cl_ff_ls_uh    = CL_FF_LS_UH_INIT;
volatile float    g_cl_ff_flux_vs  = CL_FF_FLUX_VS_INIT;
volatile float    g_cl_we_rad_s    = 0.0f;
volatile float    g_cl_vd_ff       = 0.0f;
volatile float    g_cl_vq_ff       = 0.0f;
volatile uint16_t g_cl_warmup_ticks = CL_WARMUP_INIT;
volatile float    g_cl_iref_max     = CL_IREF_MAX_INIT;
volatile float    g_cl_vmax_watch   = CL_VMAX_INIT;
volatile float    g_cl_back_gain    = CL_BACK_GAIN_INIT;
volatile uint32_t g_cl_aw_mask      = CL_AW_MASK_INIT;
volatile float    g_cl_aw_cond_thr  = CL_AW_COND_THR_INIT;

#define CL_DT_S              (1.0f / (float)FOC_CFG_PWM_FREQ)
#define CL_VLIM_RATIO        1.0f
#define CL_TWO_PI            6.28318530f

/*---------------------------------------------------------------------------
 * 静态实例
 *---------------------------------------------------------------------------*/
static struct pid_dev  s_pid_d;
static struct pid_priv s_priv_d;
static struct pid_dev  s_pid_q;
static struct pid_priv s_priv_q;

static bool     s_ready      = false;
static float    s_vmax       = 0.0f;
static float    s_vlim       = 0.0f;

static volatile float s_id_ref = 0.0f;
static volatile float s_iq_ref = 0.0f;

static float s_id_ref_ramped = 0.0f;
static float s_iq_ref_ramped = 0.0f;

static volatile cl_limit_reason_t s_limit_reason = CL_LIMIT_NONE;
static volatile uint16_t          s_sat_cnt      = 0u;
static volatile float             s_vmag_raw     = 0.0f;

static float s_vq_prev = 0.0f;
static bool  s_zero_out = false;

static float s_id_f = 0.0f;
static float s_iq_f = 0.0f;

static uint16_t s_warmup_cnt = 0u;

/*---------------------------------------------------------------------------
 * 内部工具
 *---------------------------------------------------------------------------*/
static float cl_clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static void cl_refresh_limits(void)
{
    s_vlim = s_vmax * CL_VLIM_RATIO;

    if (!s_ready) {
        return;
    }
    (void)s_pid_d.ops->set_limit(&s_priv_d, -s_vlim, s_vlim, g_cl_back_gain);
    (void)s_pid_q.ops->set_limit(&s_priv_q, -s_vlim, s_vlim, g_cl_back_gain);
}

static float cl_slew(float v, float prev, float slew)
{
    if (slew <= 0.0f) {
        return v;
    }
    if (v > prev + slew) return prev + slew;
    if (v < prev - slew) return prev - slew;
    return v;
}

static float cl_ramp(float target, float current, float slew)
{
    if (slew <= 0.0f) {
        return target;
    }
    if (target > current + slew) return current + slew;
    if (target < current - slew) return current - slew;
    return target;
}

static void cl_set_iterm(float v)
{
    if (v < 0.0f) {
        v = 0.0f;
    }
    if (!s_ready) {
        return;
    }
    (void)s_pid_d.ops->set_iterm_limit(&s_priv_d, v);
    (void)s_pid_q.ops->set_iterm_limit(&s_priv_q, v);
}

/*=============================================================================
 * 初始化
 *=============================================================================*/
void Foc_CurrentLoop_Init(void)
{
    int32_t v = 0;

    if (s_ready) {
        return;
    }

    v = 0;
    if ((sys_config_get_i32(CFG_ID_PROT_CL_VMAX_X100, &v) == 0) && (v > 0)) {
        g_cl_vmax_watch = (float)v / 100.0f;
    }
    v = 0;
    if ((sys_config_get_i32(CFG_ID_PROT_CL_IREF_MAX_A_X100, &v) == 0) && (v > 0)) {
        g_cl_iref_max = (float)v / 100.0f;
    }
    v = 0;
    if ((sys_config_get_i32(CFG_ID_PROT_CL_ITERM_MAX_X100, &v) == 0) && (v >= 0)) {
        g_cl_iterm_max_watch = (float)v / 100.0f;
    }

    if (g_cl_vmax_watch < 1.0f) {
        g_cl_vmax_watch = CL_VMAX_INIT;
    }
    s_vmax = g_cl_vmax_watch;
    s_vlim = s_vmax * CL_VLIM_RATIO;

    if (pid_dev_init(&s_pid_d, &s_priv_d, PID_MODE_POSITION) != 0) {
        rt_kprintf("[CL] pid_dev_init d failed\r\n");
        return;
    }
    if (pid_dev_init(&s_pid_q, &s_priv_q, PID_MODE_POSITION) != 0) {
        rt_kprintf("[CL] pid_dev_init q failed\r\n");
        return;
    }

    (void)s_pid_d.ops->set_param(&s_priv_d, CL_KP_INIT, CL_KI_INIT, CL_KD_INIT);
    (void)s_pid_q.ops->set_param(&s_priv_q, CL_KP_INIT, CL_KI_INIT, CL_KD_INIT);

    (void)s_pid_d.ops->set_limit(&s_priv_d, -s_vlim, s_vlim, g_cl_back_gain);
    (void)s_pid_q.ops->set_limit(&s_priv_q, -s_vlim, s_vlim, g_cl_back_gain);

    (void)s_pid_d.ops->set_iterm_limit(&s_priv_d, g_cl_iterm_max_watch);
    (void)s_pid_q.ops->set_iterm_limit(&s_priv_q, g_cl_iterm_max_watch);

    (void)s_pid_d.ops->set_aw_mode(&s_priv_d, g_cl_aw_mask);
    (void)s_pid_q.ops->set_aw_mode(&s_priv_q, g_cl_aw_mask);
    (void)s_pid_d.ops->set_aw_cond_thr(&s_priv_d, g_cl_aw_cond_thr);
    (void)s_pid_q.ops->set_aw_cond_thr(&s_priv_q, g_cl_aw_cond_thr);

    (void)s_pid_d.ops->set_diff_filter(&s_priv_d, CL_DIFF_ALPHA_INIT);
    (void)s_pid_q.ops->set_diff_filter(&s_priv_q, CL_DIFF_ALPHA_INIT);

    (void)s_pid_d.ops->set_feedforward(&s_priv_d, 0.0f, 0.0f, false, false);
    (void)s_pid_q.ops->set_feedforward(&s_priv_q, 0.0f, 0.0f, false, false);

    s_id_ref         = 0.0f;
    s_iq_ref         = 0.0f;
    s_id_ref_ramped  = 0.0f;
    s_iq_ref_ramped  = 0.0f;
    s_limit_reason   = CL_LIMIT_NONE;
    s_sat_cnt        = 0u;
    s_vmag_raw       = 0.0f;
    s_vq_prev        = 0.0f;
    s_id_f           = 0.0f;
    s_iq_f           = 0.0f;
    s_warmup_cnt     = 0u;
    s_ready          = true;

    rt_kprintf("[CL] current loop ready: vmax_x100=%ld kp_x10000=%ld "
               "ki_x100=%ld warmup=%u\r\n",
               (long)(s_vmax * 100.0f),
               (long)(CL_KP_INIT * 10000.0f),
               (long)(CL_KI_INIT * 100.0f),
               (unsigned)g_cl_warmup_ticks);
}

/*=============================================================================
 * 复位
 *=============================================================================*/
void Foc_CurrentLoop_Reset(void)
{
    if (!s_ready) {
        return;
    }
    s_pid_d.ops->reset(&s_priv_d);
    s_pid_q.ops->reset(&s_priv_q);

    s_id_ref_ramped = 0.0f;
    s_iq_ref_ramped = 0.0f;
    s_limit_reason  = CL_LIMIT_NONE;
    s_sat_cnt       = 0u;
    s_vmag_raw      = 0.0f;
    s_vq_prev       = 0.0f;
    s_id_f          = 0.0f;
    s_iq_f          = 0.0f;
    s_warmup_cnt    = 0u;
    s_zero_out      = false;
}

/*=============================================================================
 * 目标 / 参数 / 上限
 *=============================================================================*/
void Foc_CurrentLoop_SetRef(float id_ref_a, float iq_ref_a)
{
    float lim = g_cl_iref_max;

    if (lim < 0.0f) {
        lim = 0.0f;
    }
    s_id_ref = cl_clampf(id_ref_a, -lim, lim);
    s_iq_ref = cl_clampf(iq_ref_a, -lim, lim);
}

void Foc_CurrentLoop_SetRefDirect(float id_ref_a, float iq_ref_a)
{
    float lim = g_cl_iref_max;

    if (lim < 0.0f) {
        lim = 0.0f;
    }
    s_id_ref        = cl_clampf(id_ref_a, -lim, lim);
    s_iq_ref        = cl_clampf(iq_ref_a, -lim, lim);
    s_id_ref_ramped = s_id_ref;
    s_iq_ref_ramped = s_iq_ref;
}

void Foc_CurrentLoop_SetGains(float kp, float ki, float kd)
{
    if (!s_ready) {
        return;
    }
    (void)s_pid_d.ops->set_param(&s_priv_d, kp, ki, kd);
    (void)s_pid_q.ops->set_param(&s_priv_q, kp, ki, kd);
}

void Foc_CurrentLoop_SetITermMax(float v)
{
    cl_set_iterm(v);
}

void Foc_CurrentLoop_SetAntiWindup(uint32_t mask, float cond_thr)
{
    if (!s_ready) {
        return;
    }
    (void)s_pid_d.ops->set_aw_mode(&s_priv_d, mask);
    (void)s_pid_q.ops->set_aw_mode(&s_priv_q, mask);
    (void)s_pid_d.ops->set_aw_cond_thr(&s_priv_d, cond_thr);
    (void)s_pid_q.ops->set_aw_cond_thr(&s_priv_q, cond_thr);
}

void Foc_CurrentLoop_SetBackGain(float v)
{
    if (v < 0.0f) {
        v = 0.0f;
    }
    if (v > 1.0f) {
        v = 1.0f;
    }
    g_cl_back_gain = v;
    cl_refresh_limits();
}

void Foc_CurrentLoop_SetFF(uint8_t en)
{
    g_cl_ff_enable = (en != 0u) ? 1u : 0u;
}

void Foc_CurrentLoop_SetVmax(float vmax_v)
{
    if (vmax_v < 1.0f) {
        return;
    }
    s_vmax = vmax_v;
    cl_refresh_limits();
}

void Foc_CurrentLoop_ApplyParams(float kp, float ki, float kd,
                                 float vmax_v, float iterm_max_v, float fb_alpha)
{
    if (!s_ready) {
        return;
    }

    if (vmax_v < 1.0f) {
        vmax_v = CL_VMAX_INIT;
    }
    s_vmax = vmax_v;
    cl_refresh_limits();

    (void)s_pid_d.ops->set_param(&s_priv_d, kp, ki, kd);
    (void)s_pid_q.ops->set_param(&s_priv_q, kp, ki, kd);

    cl_set_iterm(iterm_max_v);

    if (fb_alpha < 0.0f) fb_alpha = 0.0f;
    if (fb_alpha > 1.0f) fb_alpha = 1.0f;
    g_cl_fb_alpha = fb_alpha;
}

/*=============================================================================
 * 每拍计算
 *=============================================================================*/
void Foc_CurrentLoop_Step(float *vd, float *vq, float *theta_e)
{
    float fb_d, fb_q, th;
    float out_d, out_q;
    float vd_tot, vq_tot;
    float vd_ff = 0.0f, vq_ff = 0.0f;
    cl_limit_reason_t reason = CL_LIMIT_NONE;

    g_foc_diag_flags |= FOC_DIAG_CUR_STEP;

    if ((vd == NULL) || (vq == NULL) || (theta_e == NULL)) {
        return;
    }

    s_zero_out = false;

    if (!s_ready) {
        *vd = 0.0f;
        *vq = 0.0f;
        *theta_e = 0.0f;
        return;
    }

    th = Foc_Feedback_GetElecAngleRad(CFG_MOTOR_POLE_PAIRS);

    /* ---- 进入预热：零矢量，等待 PWM/反馈稳定 ---- */
    if (s_warmup_cnt < g_cl_warmup_ticks) {
        g_foc_diag_flags |= FOC_DIAG_CUR_WARMUP;
        s_warmup_cnt++;
        s_vq_prev = 0.0f;
        *vd = 0.0f;
        *vq = 0.0f;
        *theta_e = th;
        return;
    }

    /* ---- 反馈 ---- */
    g_foc_diag_flags |= FOC_DIAG_CUR_ACTIVE;
    if ((s_id_ref != 0.0f) || (s_iq_ref != 0.0f)) {
        g_foc_diag_flags |= FOC_DIAG_CUR_REF_NZ;
    }
    fb_d = g_fc_id;
    fb_q = g_fc_iq;

    {
        float a = g_cl_fb_alpha;

        if (a < 0.0f) a = 0.0f;
        if (a > 1.0f) a = 1.0f;
        s_id_f += a * (fb_d - s_id_f);
        s_iq_f += a * (fb_q - s_iq_f);
        fb_d = s_id_f;
        fb_q = s_iq_f;
    }

    /* ---- ref 斜坡 ---- */
    s_id_ref_ramped = cl_ramp(s_id_ref, s_id_ref_ramped, g_cl_ref_slew);
    s_iq_ref_ramped = cl_ramp(s_iq_ref, s_iq_ref_ramped, g_cl_ref_slew);

    /* ---- PID 计算（PID 自身前馈关闭；dq 前馈单独加）---- */
    out_d = s_pid_d.ops->calc(&s_priv_d, fb_d, s_id_ref_ramped, 0.0f, 0.0f, CL_DT_S);
    out_q = s_pid_q.ops->calc(&s_priv_q, fb_q, s_iq_ref_ramped, 0.0f, 0.0f, CL_DT_S);

    /* ---- dq 解耦 + 反电动势前馈 ---- */
    g_cl_we_rad_s = 0.0f;
    g_cl_vd_ff    = 0.0f;
    g_cl_vq_ff    = 0.0f;
    if (g_cl_ff_enable) {
        float rpm  = Foc_Feedback_GetSpeedRpm();
        float we   = rpm * (CL_TWO_PI * (float)CFG_MOTOR_POLE_PAIRS / 60.0f);
        float ls   = g_cl_ff_ls_uh * 1e-6f;
        float rs   = g_cl_ff_rs_ohm;
        float flux = g_cl_ff_flux_vs;

        vd_ff = -we * ls * fb_q;
        vq_ff =  we * ls * fb_d + we * flux + rs * s_iq_ref_ramped;

        g_cl_we_rad_s = we;
        g_cl_vd_ff    = vd_ff;
        g_cl_vq_ff    = vq_ff;
    }

    vd_tot = out_d + vd_ff;
    vq_tot = out_q + vq_ff;

    s_vmag_raw = sqrtf(vd_tot * vd_tot + vq_tot * vq_tot);

    /* ---- 受限判定（优先级：保护 > 电压 > 自身限幅）---- */
    if (g_fp_state != FP_STATE_NORMAL) {
        reason = CL_LIMIT_PROTECT;
    } else if (s_vmag_raw > s_vmax) {
        reason = CL_LIMIT_VOLTAGE;
    } else if ((out_d >= s_vlim) || (out_d <= -s_vlim) ||
               (out_q >= s_vlim) || (out_q <= -s_vlim)) {
        reason = CL_LIMIT_SELF;
    } else {
        reason = CL_LIMIT_NONE;
    }

    s_limit_reason = reason;

    if (reason != CL_LIMIT_NONE) {
        if (s_sat_cnt < 0xFFFFu) {
            s_sat_cnt++;
        }
    } else {
        s_sat_cnt = 0u;
    }

    /* ---- 输出斜率限制 + 最终矢量限幅 ---- */
    vq_tot = cl_slew(vq_tot, s_vq_prev, g_cl_vq_slew);
    s_vq_prev = vq_tot;

    {
        float vmag = sqrtf(vd_tot * vd_tot + vq_tot * vq_tot);

        if (vmag > s_vlim) {
            float k = s_vlim / vmag;

            vd_tot *= k;
            vq_tot *= k;
        }
    }

    *vd      = vd_tot;
    *vq      = vq_tot;
    *theta_e = th;
}

/*=============================================================================
 * 零矢量输出（短路制动）
 *=============================================================================*/
void Foc_CurrentLoop_OutputZeroVector(float *vd, float *vq, float *theta_e)
{
    if ((vd == NULL) || (vq == NULL) || (theta_e == NULL)) {
        return;
    }

    if (!s_zero_out) {
        s_zero_out = true;
        if (s_ready) {
            s_pid_d.ops->reset(&s_priv_d);
            s_pid_q.ops->reset(&s_priv_q);
            s_id_ref_ramped = 0.0f;
            s_iq_ref_ramped = 0.0f;
            s_vq_prev       = 0.0f;
            s_limit_reason  = CL_LIMIT_NONE;
            s_sat_cnt       = 0u;
            s_vmag_raw      = 0.0f;
        }
    }

    *vd = 0.0f;
    *vq = 0.0f;
    *theta_e = Foc_Feedback_GetElecAngleRad(CFG_MOTOR_POLE_PAIRS);
}

/*=============================================================================
 * 查询
 *=============================================================================*/
bool Foc_CurrentLoop_IsReady(void)
{
    return s_ready;
}

bool Foc_CurrentLoop_IsActive(void)
{
    if (!s_ready) {
        return false;
    }
    return (s_warmup_cnt >= g_cl_warmup_ticks);
}

bool Foc_CurrentLoop_IsLimited(void)
{
    return (s_limit_reason != CL_LIMIT_NONE);
}

cl_limit_reason_t Foc_CurrentLoop_GetLimitReason(void)
{
    return s_limit_reason;
}

uint16_t Foc_CurrentLoop_GetSatCnt(void)
{
    return s_sat_cnt;
}

float Foc_CurrentLoop_GetVmagRaw(void)
{
    return s_vmag_raw;
}

float Foc_CurrentLoop_GetVmax(void)
{
    return s_vmax;
}

float Foc_CurrentLoop_GetIdRefRamped(void)
{
    return s_id_ref_ramped;
}

float Foc_CurrentLoop_GetIqRefRamped(void)
{
    return s_iq_ref_ramped;
}

float Foc_CurrentLoop_GetIdRef(void)
{
    return s_id_ref;
}

float Foc_CurrentLoop_GetIqRef(void)
{
    return s_iq_ref;
}
