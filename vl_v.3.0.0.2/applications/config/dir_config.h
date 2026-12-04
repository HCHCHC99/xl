/**
 * @file    dir_config.h
 * @brief   方向约定（编译期宏，2026-11-24）
 *
 * ============================================================
 * 为什么需要这两个宏
 * ============================================================
 * 工程里有两套坐标，各自需要一个"正方向"约定：
 *   1. FOC 位置环：ch0 / `rev`（rev，电机圈）
 *   2. 业务层筒角：`t_axis zero` 之后的筒角（0.1°）
 *
 * 现场如果发现"ch0 增大时电机实际是顺时针"或"筒角增大时实际是顺时针"，
 * 改对应的宏即可，不用翻代码。
 *
 * ============================================================
 * CFG_FOC_POS_DIR（只改对外坐标，不改物理转向）
 * ============================================================
 *   0 = ch0 / `rev` 增大 → 电机逆时针（CCW）
 *   1 = ch0 / `rev` 增大 → 电机顺时针（CW）
 *
 * 作用点**仅限对外坐标**：
 *   - `rev` / `position` 命令的输入值
 *   - `focmode 10`、VOFA ch0~ch2、`t_axis stat` 的 rev 显示
 *
 * **不动**换相、**不动** `g_enc_elec_dir`，所以改了不需要重做 mode 3。
 * 真实硬件转向反了，仍应通过换相/接线或 mode 3 标定解决。
 *
 * ============================================================
 * CFG_SWING_ANGLE_DIR（业务方向，落慢区）
 * ============================================================
 *   0 = 筒角增大 → 电机逆时针（CCW）
 *   1 = 筒角增大 → 电机顺时针（CW）
 *
 * 它只作为配置项 `swing_dir_polarity` 的**默认值**：
 *   - `swing_dir_polarity` 存在慢区（SYSTEM 记录），全片擦除后无有效记录，
 *     此时用本宏值 —— 也就是"下一次烧录后的有效设置"；
 *   - 有记录时以记录为准，现场可用
 *     `t_cfg set swing_dir_polarity 0|1 save` 覆盖（重启生效）。
 *
 * 作用点：`axis_raw_x10()`、`axis_angle_to_rev()`、
 *         状态帧 B5-6、VOFA ch19（都经 `g_swing_dir_polarity`）。
 */

#ifndef __DIR_CONFIG_H
#define __DIR_CONFIG_H

#include "param_defaults.h"

#ifdef __cplusplus
extern "C" {
#endif

/* FOC 对外坐标方向：0=ch0↑→CCW，1=ch0↑→CW */
#ifndef CFG_FOC_POS_DIR
#define CFG_FOC_POS_DIR             PDEF_FOC_POS_DIR
#endif

/* 筒角方向：0=角度↑→CCW，1=角度↑→CW（同时是 swing_dir_polarity 的默认值） */
/* 筒角 UI 方向：0=不反向，1=反向。
 * 内部机械/电角度正方向统一由 g_enc_elec_dir 决定，
 * 该宏只作为 swing_dir_polarity 的默认值，用于 HMI 左右显示翻转。 */
#ifndef CFG_SWING_ANGLE_DIR
#define CFG_SWING_ANGLE_DIR         PDEF_SWING_ANGLE_DIR
#endif

/* 由宏导出的符号/极性（不要在别处重复定义） */
#define CFG_FOC_POS_SIGN            (((CFG_FOC_POS_DIR) != 0) ? (-1.0f) : (1.0f))
#define CFG_SWING_ANGLE_POLARITY    (((CFG_SWING_ANGLE_DIR) != 0) ? 1U : 0U)

#ifdef __cplusplus
}
#endif

#endif /* __DIR_CONFIG_H */