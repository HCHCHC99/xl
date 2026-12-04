/**
 * @file    param_map.h
 * @brief   参数存储分区映射、记录布局与编译期约束
 * @note    方案见 移植过程.md §10.15 / 业务.md 第 12 章
 *
 * ============================================================
 * 设计要点（改动前必读）
 * ============================================================
 * 1. 扇区 8KB，地址按 0x00000000 别名，扇区号 = 地址 / 0x2000。
 * 2. 扇区 62（0x7C000~0x7DFFF）被其他功能占用，本模块不得使用。
 * 3. 慢区（MOTION/ANGLE_MECH/SYSTEM/DEVICE）各占 1 个扇区，
 *    不设擦除次数上限；erase_count 仅递增用于诊断。
 * 4. 快区占 59~61 共 3 个扇区。每个扇区先原地擦除重用，擦除次数
 *    达到 10000 后，下一次该扇区写满才按 61 → 60 → 59 → 61 换扇。
 * 5. 记录只存关键量，单条记录 <= PARAM_MAX_RECORD_SIZE(256)。
 *    布局变化时换 magic，不设 version 字段：同一 magic 下按
 *    sequence_id 取最大者。
 * ============================================================
 */

#ifndef __PARAM_MAP_H
#define __PARAM_MAP_H

#include <stdint.h>
#include <stddef.h>

#include "../angle/mech_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 1. 物理分区
 * ============================================================ */
#define PARAM_SECTOR_SIZE           0x2000U      /* 8 KB */
#define PARAM_RECORD_ALIGN          4U

/* 扇区号
 * ------------------------------------------------------------
 * 【2026-12-02 布局调整】代码段曾涨到 0x72464，顶穿原参数区起点 0x70000。
 * 现把第 56、57 扇区（0x70000~0x73FFF，共 16 KB）让给代码，
 * 参数区整体上移到第 58 扇区起（0x74000），代码上限提到 0x74000（464 KB）。
 *
 *   56,57 : 应用代码（原 MOTION / ANGLE_MECH 让出）
 *   58    : MOTION
 *   59,60 : FAST 快区（3 → 2 扇区，磨损寿命减半）
 *   61    : ANGLE_MECH（含 ABS_CAL 记录）
 *   62    : SYSTEM
 *   63    : DEVICE
 * ------------------------------------------------------------ */
#define PARAM_SEC_CODE_RESERVED     56U          /* 0x70000~0x73FFF：留给代码，禁止再用 */
#define PARAM_SEC_MOTION            58U          /* 0x74000~0x75FFF */
#define PARAM_SEC_FAST_END          59U          /* 快区最低扇区 0x76000~0x77FFF */
#define PARAM_SEC_FAST_START        60U          /* 快区最高扇区 0x78000~0x79FFF */
#define PARAM_SEC_ANGLE_MECH        61U          /* 0x7A000~0x7BFFF（含 SPI/电角度标定） */
#define PARAM_SEC_SYSTEM            62U          /* 0x7C000~0x7DFFF */
#define PARAM_SEC_ABS_CAL           61U          /* 兼容旧名：已并入 ANGLE_MECH 记录 */
#define PARAM_SEC_RESERVED          61U          /* 兼容旧名 */
#define PARAM_SEC_DEVICE            63U          /* 0x7E000~0x7FFFF */

#define PARAM_SEC_ADDR(sec)         ((uint32_t)(sec) * PARAM_SECTOR_SIZE)

/* 快区扇区数 */
#define PARAM_FAST_SECTOR_COUNT     (PARAM_SEC_FAST_START - PARAM_SEC_FAST_END + 1U)
/* 每扇区擦除次数上限（仅快区；0 = 不限） */
#define PARAM_FAST_MAX_ERASE_LIFE   10000U

/* 单条记录上限 */
#define PARAM_MAX_RECORD_SIZE       320U

/* 记录头/尾相对偏移（所有记录统一） */
#define PARAM_REC_OFF_HEAD          0U
#define PARAM_REC_OFF_SEQ           4U
#define PARAM_REC_OFF_ERASE         8U
#define PARAM_REC_HDR_SIZE          12U

/* ============================================================
 * 2. 记录 magic（成对出现，尾部必须等于头部取反的低 16 位模式）
 * ============================================================ */
#define PARAM_MAGIC_MOTION          0x5501A001U
#define PARAM_MAGIC_SYSTEM          0x5502A012U
#define PARAM_MAGIC_ANGLE_MECH      0x5503A003U
#define PARAM_MAGIC_DEVICE          0x5504A004U
#define PARAM_MAGIC_FAST            0x5505A015U
#define PARAM_MAGIC_ABS_CAL         0x5506A016U

#define PARAM_TAIL_OF(m)            ((uint32_t)((m) ^ 0xA5A5A5A5U))

/* ============================================================
 * 3. 编译期断言
 * ============================================================ */
#define PARAM_STATIC_ASSERT(cond, tag) \
    typedef char param_static_assert_##tag[(cond) ? 1 : -1]

/* 记录大小必须 <= 256 且 4 字节对齐 */
#define PARAM_ASSERT_REC(name, type) \
    PARAM_STATIC_ASSERT(sizeof(type) <= PARAM_MAX_RECORD_SIZE, name##_size_le_256); \
    PARAM_STATIC_ASSERT((sizeof(type) % PARAM_RECORD_ALIGN) == 0U, name##_size_align4); \
    PARAM_STATIC_ASSERT(offsetof(type, head) == PARAM_REC_OFF_HEAD, name##_off_head); \
    PARAM_STATIC_ASSERT(offsetof(type, tail) == sizeof(type) - 4U, name##_off_tail)

/* 【2026-12-02】新布局：56/57 让给代码，参数区从第 58 扇区起。
 * 断言不再是"单调递增"，改为"顺序 + 两两不重叠 + 不侵入代码区"。 */
PARAM_STATIC_ASSERT(PARAM_SEC_FAST_END <= PARAM_SEC_FAST_START, sec_fast_order);

/* 最低扇区必须 >= 58，否则会重新侵占已让给代码的 56/57 */
PARAM_STATIC_ASSERT((PARAM_SEC_MOTION     >= PARAM_SEC_CODE_RESERVED + 2U) &&
                    (PARAM_SEC_FAST_END   >= PARAM_SEC_CODE_RESERVED + 2U) &&
                    (PARAM_SEC_FAST_START >= PARAM_SEC_CODE_RESERVED + 2U) &&
                    (PARAM_SEC_ANGLE_MECH >= PARAM_SEC_CODE_RESERVED + 2U) &&
                    (PARAM_SEC_SYSTEM     >= PARAM_SEC_CODE_RESERVED + 2U) &&
                    (PARAM_SEC_DEVICE     >= PARAM_SEC_CODE_RESERVED + 2U),
                    sec_above_code_region);

/* 单扇区组两两不同，且都不落在 FAST 的两个扇区里 */
PARAM_STATIC_ASSERT((PARAM_SEC_MOTION     != PARAM_SEC_FAST_END)   &&
                    (PARAM_SEC_MOTION     != PARAM_SEC_FAST_START) &&
                    (PARAM_SEC_MOTION     != PARAM_SEC_ANGLE_MECH) &&
                    (PARAM_SEC_MOTION     != PARAM_SEC_SYSTEM)     &&
                    (PARAM_SEC_MOTION     != PARAM_SEC_DEVICE), sec_motion_unique);

PARAM_STATIC_ASSERT((PARAM_SEC_ANGLE_MECH != PARAM_SEC_FAST_END)   &&
                    (PARAM_SEC_ANGLE_MECH != PARAM_SEC_FAST_START) &&
                    (PARAM_SEC_ANGLE_MECH != PARAM_SEC_SYSTEM)     &&
                    (PARAM_SEC_ANGLE_MECH != PARAM_SEC_DEVICE), sec_angle_mech_unique);

PARAM_STATIC_ASSERT((PARAM_SEC_SYSTEM     != PARAM_SEC_FAST_END)   &&
                    (PARAM_SEC_SYSTEM     != PARAM_SEC_FAST_START) &&
                    (PARAM_SEC_SYSTEM     != PARAM_SEC_DEVICE), sec_system_unique);

PARAM_STATIC_ASSERT(PARAM_SEC_DEVICE > 0U, sec_device_valid);

/* ============================================================
 * 4. MOTION：电机 / PWM / 转速 / 堵转（24 项 sys_config）
 * ============================================================ */
#define PARAM_MOTION_CFG_COUNT      49U

typedef struct {
    uint32_t head;
    uint32_t seq;
    uint32_t erase_count;
    uint32_t cfg[PARAM_MOTION_CFG_COUNT];   /* 与 s_motion_ids[] 一一对应 */
    uint32_t checksum;                      /* CRC32 over [0, checksum) */
    uint32_t tail;
} param_motion_rec_t;

/* ============================================================
 * 5. SYSTEM：整车 / ACC / CAN / 看门狗 / 机械 / 欠压 / 举升传感器阈值 / 限位保持 / 过零停车 / CAN 故障门限 / 位置环可调参数（38 项）
 * ============================================================ */
#define PARAM_SYSTEM_CFG_COUNT      38U
#define PARAM_MODE_REC_MAGIC        0x4D4F4445U   /* "MODE" */

typedef struct {
    uint32_t rec_magic;
    uint8_t  default_mode;
    uint8_t  allowed_modes;
    uint8_t  factory_lock;
    uint8_t  cap_override;
    uint32_t test_timeout_ms;
    uint32_t reserved[4];
} param_mode_payload_t;

typedef struct {
    uint32_t head;
    uint32_t seq;
    uint32_t erase_count;
    uint32_t cfg[PARAM_SYSTEM_CFG_COUNT];
    param_mode_payload_t mode;
    uint32_t checksum;
    uint32_t tail;
} param_system_rec_t;

/* ============================================================
 * 6. ANGLE_MECH：机械 active 行 + 三选择子 + 系统标定量
 * ============================================================ */
#define PARAM_AM_REC_MAGIC          0x414D5231U   /* "AMR1" */

typedef struct {
    uint32_t    rec_magic;

    /* t_mech_set 可改的 active 行整行保存，避免只存 5 个字段丢配置 */
    mech_cfg_t  row;
    uint8_t     active;         /* 原表 active 行索引 */
    uint8_t     count;          /* 原表有效行数 */
    uint8_t     enc_sel;        /* 0x0A01 */
    uint8_t     iin_sel;        /* 0x0A02 */
    uint8_t     iout_sel;       /* 0x0A03 */

    /* sys_param 关键量 */
    uint8_t     enc_zero_valid;
    uint8_t     teeth_type;
    uint8_t     is_calibrated;
    uint8_t     teeth_clear_action;
    uint16_t    enc_zero_raw[3];   /* Z0/Z1/Z2 */
    uint16_t    lift_zero_voltage_mv;

    /* ABS_CAL: dev1 electrical-angle calibration */
    int32_t     dev1_elec_offset;
    uint16_t    abs_cpr;
    uint8_t     abs_pole_pairs;
    int8_t      abs_elec_dir;
    uint8_t     abs_valid;
    uint8_t     tube_abs_valid;
    int32_t     tube_abs_offset_x10;   /* abs_angle -> tube angle offset */
} param_am_payload_t;

typedef struct {
    uint32_t head;
    uint32_t seq;
    uint32_t erase_count;
    param_am_payload_t payload;
    uint32_t checksum;
    uint32_t tail;
} param_am_rec_t;

/* ============================================================
 * 7. DEVICE：设备信息关键字段
 * ============================================================ */
#define PARAM_DEV_REC_MAGIC         0x44455652U   /* "DEVR" */

typedef struct {
    uint32_t rec_magic;
    uint8_t  sn[16];
    uint8_t  name[32];
    uint32_t model;
    uint32_t hw_version;
    uint32_t sw_version;
    uint8_t  sw_version_str[16];
    uint32_t manufacture_date;
    uint32_t first_boot_timestamp;
} param_dev_payload_t;

typedef struct {
    uint32_t head;
    uint32_t seq;
    uint32_t erase_count;
    param_dev_payload_t payload;
    uint32_t checksum;
    uint32_t tail;
} param_dev_rec_t;

/* ============================================================
 * 8. FAST：ABZ 电角度零点 / 筒角快照 / 对齐指纹
 *    （SPI 绝对编码器仅保留 source=1 的语义位置，本阶段恒 0）
 * ============================================================ */
#define PARAM_FAST_REC_MAGIC        0x46415332U   /* "FAS2" */

typedef struct {
    uint32_t rec_magic;
    uint32_t snapshot_seq;
} param_fast_payload_t;

typedef struct {
    uint32_t head;
    uint32_t seq;
    uint32_t erase_count;
    param_fast_payload_t payload;
    uint32_t checksum;
    uint32_t tail;
} param_fast_rec_t;

/* ============================================================
 * 9b. ABS_CAL: dev2 electrical-angle calibration
 * ============================================================ */
typedef struct {
    uint32_t rec_magic;
    uint32_t calib_count;
    int32_t  dev1_elec_offset;
    uint16_t cpr;
    uint8_t  pole_pairs;
    int8_t   elec_dir;
    uint8_t  valid;
    uint8_t  reserved[3];
} param_abs_cal_payload_t;

typedef struct {
    uint32_t head;
    uint32_t seq;
    uint32_t erase_count;
    param_abs_cal_payload_t payload;
    uint32_t checksum;
    uint32_t tail;
} param_abs_cal_rec_t;

/* ============================================================
 * 9. 记录大小断言
 * ============================================================ */
PARAM_ASSERT_REC(motion, param_motion_rec_t);
PARAM_ASSERT_REC(system, param_system_rec_t);
PARAM_ASSERT_REC(angle_mech, param_am_rec_t);
PARAM_ASSERT_REC(device, param_dev_rec_t);
PARAM_ASSERT_REC(fast, param_fast_rec_t);
PARAM_ASSERT_REC(abs_cal, param_abs_cal_rec_t);

/* 快区容量：每条记录至少能放 1 条 */
PARAM_STATIC_ASSERT((PARAM_SECTOR_SIZE / sizeof(param_fast_rec_t)) >= 2U, fast_capacity);

#ifdef __cplusplus
}
#endif

#endif /* __PARAM_MAP_H */
