/*
 * Copyright (c) 2006-2022, RT-Thread Development Team
 * Copyright (c) 2022, Xiaohua Semiconductor Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author               Notes
 * 2022-04-28     CDT                  first version
 * 2022-06-07     xiaoxiaolisunny      add hc32f460 series
 * 2022-06-08     CDT                  fix a bug of RT_CAN_CMD_SET_FILTER
 * 2022-06-15     lianghongquan        fix bug, FILTER_COUNT, RT_CAN_CMD_SET_FILTER, interrupt setup and processing.
 */

#include "drv_can.h"
#include <drv_config.h>
#include <board_config.h>

#ifdef BSP_USING_CAN
#define LOG_TAG    "drv_can"

#if !defined(BSP_USING_CAN1) && !defined(BSP_USING_CAN2)
    #error "Please define at least one BSP_USING_CANx"
#endif

#if defined (HC32F4A0)
    #define FILTER_COUNT                                    (16)
    #define CAN1_INT_SRC                                    (INT_SRC_CAN1_HOST)
    #define CAN2_INT_SRC                                    (INT_SRC_CAN2_HOST)
#endif

#if defined (HC32F460)
    #define FILTER_COUNT                                    (8)
    #define CAN1_INT_SRC                                    (INT_SRC_CAN_INT)
#endif

enum
{
#ifdef BSP_USING_CAN1
    CAN1_INDEX,
#endif
#ifdef BSP_USING_CAN2
    CAN2_INDEX,
#endif
    CAN_INDEX_MAX,
};

struct can_baud_rate_tab
{
    rt_uint32_t baud_rate;
    stc_can_bit_time_config_t ll_sbt;
};

static const struct can_baud_rate_tab g_baudrate_tab[] =
{
    {CAN1MBaud,   CAN_BIT_TIME_CONFIG_1M_BAUD},
    {CAN800kBaud, CAN_BIT_TIME_CONFIG_800K_BAUD},
    {CAN500kBaud, CAN_BIT_TIME_CONFIG_500K_BAUD},
    {CAN250kBaud, CAN_BIT_TIME_CONFIG_250K_BAUD},
    {CAN125kBaud, CAN_BIT_TIME_CONFIG_125K_BAUD},
    {CAN100kBaud, CAN_BIT_TIME_CONFIG_100K_BAUD},
    {CAN50kBaud,  CAN_BIT_TIME_CONFIG_50K_BAUD},
    {CAN20kBaud,  CAN_BIT_TIME_CONFIG_20K_BAUD},
    {CAN10kBaud,  CAN_BIT_TIME_CONFIG_10K_BAUD},
};

typedef struct
{
    struct rt_can_device rt_can;
    struct can_dev_init_params init;
    CM_CAN_TypeDef *instance;
    stc_can_init_t ll_init;
} can_device;

static can_device g_can_dev_array[] =
{
#if defined (HC32F4A0)
#ifdef BSP_USING_CAN1
    {
        {0},
        CAN1_INIT_PARAMS,
        .instance = CM_CAN1,
    },
#endif
#ifdef BSP_USING_CAN2
    {
        {0},
        CAN2_INIT_PARAMS,
        .instance = CM_CAN2,
    },
#endif
#endif

#if defined (HC32F460)
#ifdef BSP_USING_CAN1
    {
        {0},
        CAN1_INIT_PARAMS,
        .instance = CM_CAN,
    },
#endif
#endif
};

/* ============================================================
 * 【2026-12-02】CAN bus-off 自动恢复
 * ------------------------------------------------------------
 * 背景：13V 掉电时 CAN 收发器失电，而 MCU 若仍由调试器 3.3V 供电，
 *       can_tx 会继续发送 → 无 ACK → TEC 累积 → bus-off。HC32 的
 *       bus-off 只能靠"复位 CAN 单元"退出，原 _can_isr() 里这一分支
 *       是空的，于是 13V 恢复后 CAN 永久静默。
 *
 * 做法：ISR 里只置标志 + 释放信号量；低优先级线程延迟 200ms（等收发器
 *       与电源稳定）后执行 DeInit → Init（沿用 ll_init，含波特率/过滤器）
 *       → 重开中断（RX/TX/ERR）。全程不碰应用层。
 * ============================================================ */
#define CAN_RECOVER_DELAY_MS       200U
#define CAN_RECOVER_THREAD_PRIO    22
#define CAN_RECOVER_STACK_SIZE     768U

extern rt_err_t rt_hw_board_can_init(CM_CAN_TypeDef *CANx);

static struct rt_semaphore  s_can_recover_sem;
static rt_thread_t          s_can_recover_tid = RT_NULL;
static volatile rt_uint32_t s_can_busoff_cnt[CAN_INDEX_MAX];
static volatile rt_uint8_t  s_can_busoff_req[CAN_INDEX_MAX];

/* ============================================================
 * 【2026-12-02 临时诊断】CAN 状态打印
 * ============================================================ */
static volatile rt_uint32_t s_can_isr_cnt      = 0U;
/* 【2026-12-05】ISR 分类计数：用于判断"帧发出去了但 ok 不涨"到底卡在哪。
 * ptb_tx=0 而 rx 在涨 → PTB 完成中断没进 ISR（中断使能/标志问题）；
 * ptb_tx 在涨而 ok 不涨 → 中断进了但 completion 没被正确消费。 */
static volatile rt_uint32_t s_isr_ptb_tx       = 0U;
static volatile rt_uint32_t s_isr_stb_tx       = 0U;
static volatile rt_uint32_t s_isr_rx           = 0U;
static volatile rt_uint32_t s_isr_arb_lost     = 0U;
static volatile rt_uint32_t s_isr_tx_aborted   = 0U;
/* s_can_isr_log_left 已随 ISR 临时日志一起删除 */
static volatile rt_uint32_t s_can_send_err     = 0U;
static volatile rt_uint32_t s_can_restart_cnt  = 0U;

static void _can_dbg_state(const char *tag, can_device *dev)
{
    stc_can_error_info_t e = {0};
    rt_uint32_t st;

    (void)CAN_GetErrorInfo(dev->instance, &e);
    st = (rt_uint32_t)CAN_GetStatusValue(dev->instance);
    rt_kprintf("[CAN] %s stat=0x%08X tec=%u rec=%u etype=%u "
               "busoff=%u isr=%u restart=%u req=%u send_err=%u\n",
               tag,
               (unsigned)st,
               (unsigned)e.u8TxErrorCount, (unsigned)e.u8RxErrorCount,
               (unsigned)e.u8ErrorType,
               (unsigned)s_can_busoff_cnt[0],
               (unsigned)s_can_isr_cnt,
               (unsigned)s_can_restart_cnt,
               (unsigned)s_can_busoff_req[0],
               (unsigned)s_can_send_err);
    /* 【2026-12-05】ISR 分类：判断"帧发出去了但 ok 不涨"卡在哪一环 */
    rt_kprintf("[CAN] irq: ptb_tx=%u stb_tx=%u rx=%u arblost=%u txabort=%u\n",
               (unsigned)s_isr_ptb_tx, (unsigned)s_isr_stb_tx,
               (unsigned)s_isr_rx, (unsigned)s_isr_arb_lost,
               (unsigned)s_isr_tx_aborted);
}

/* 打开 RX/TX/ERR 全部中断。注意：bus-off 要靠 ERR_INT 才能进 ISR，
 * 而应用层 rt_device_open 只传 INT_TX|INT_RX，所以这里统一补上。 */
static void _can_irq_all_enable(can_device *dev)
{
    CAN_IntCmd(dev->instance, CAN_INT_RX,            ENABLE);
    CAN_IntCmd(dev->instance, CAN_INT_RX_BUF_WARN,   ENABLE);
    CAN_IntCmd(dev->instance, CAN_INT_RX_BUF_FULL,   ENABLE);
    CAN_IntCmd(dev->instance, CAN_INT_RX_OVERRUN,    ENABLE);
    CAN_IntCmd(dev->instance, CAN_INT_STB_TX,        ENABLE);
    CAN_IntCmd(dev->instance, CAN_INT_PTB_TX,        ENABLE);

    CAN_IntCmd(dev->instance, CAN_INT_ERR_INT,       ENABLE);
    CAN_IntCmd(dev->instance, CAN_INT_ARBITR_LOST,   ENABLE);
    CAN_IntCmd(dev->instance, CAN_INT_ERR_PASSIVE,   ENABLE);
    CAN_IntCmd(dev->instance, CAN_INT_BUS_ERR,       ENABLE);
}

/* 复位并重建 CAN 单元（恢复的唯一可靠手段） */
static void _can_restart(can_device *dev, rt_uint32_t idx)
{
    rt_uint32_t cnt;

    _can_dbg_state("before-restart", dev);
    CAN_DeInit(dev->instance);
    (void)rt_hw_board_can_init(dev->instance);          /* 引脚复用/PHY 使能 */
    (void)CAN_Init(dev->instance, &dev->ll_init);       /* 含波特率与过滤器 */
    _can_irq_all_enable(dev);
    (void)CAN_ClearStatus(dev->instance, CAN_FLAG_ALL);
    s_can_restart_cnt++;
    _can_dbg_state("after-restart", dev);

    s_can_busoff_req[idx] = 0U;
    cnt = s_can_busoff_cnt[idx];
    rt_kprintf("[CAN] bus-off recovered (idx=%u, total=%u)\n",
               (unsigned)idx, (unsigned)cnt);
}

static void _can_recover_entry(void *param)
{
    (void)param;

    while (1)
    {
        if (rt_sem_take(&s_can_recover_sem, RT_WAITING_FOREVER) != RT_EOK)
        {
            continue;
        }
        /* 等 13V/收发器稳定，避免刚恢复又被打回 bus-off */
        rt_thread_mdelay(CAN_RECOVER_DELAY_MS);

        for (rt_uint32_t i = 0; i < CAN_INDEX_MAX; i++)
        {
            if (s_can_busoff_req[i] != 0U)
            {
                _can_restart(&g_can_dev_array[i], i);
            }
        }
    }
}

/* bus-off 累计次数（供 t_cantx 等诊断读取） */
rt_uint32_t rt_hw_can_get_busoff_count(void)
{
    return s_can_busoff_cnt[0];
}

/* 【2026-12-03】接收溢出计数：ISR 只累加，不打印；
 * 由 app_main 每秒汇总打印，避免中断里调 kprintf。 */
static volatile rt_uint32_t s_can_rx_ovr_cnt = 0U;

rt_uint32_t rt_hw_can_get_rx_overrun_count(void)
{
    rt_uint32_t n = s_can_rx_ovr_cnt;

    s_can_rx_ovr_cnt = 0U;      /* 读即清零（供周期汇总） */
    return n;
}

/* msh 主动查询（供 t_candbg） */
void rt_hw_can_dbg_dump(void)
{
    _can_dbg_state("dump", &g_can_dev_array[0]);
}

static rt_uint32_t _get_can_baud_index(rt_uint32_t baud)
{
    rt_uint32_t len, index;

    len = sizeof(g_baudrate_tab) / sizeof(g_baudrate_tab[0]);
    for (index = 0; index < len; index++)
    {
        if (g_baudrate_tab[index].baud_rate == baud)
            return index;
    }

    return 0; /* default baud is CAN1MBaud */
}

static rt_uint32_t _get_can_work_mode(rt_uint32_t mode)
{
    rt_uint32_t work_mode;
    switch (mode)
    {
    case RT_CAN_MODE_NORMAL:
        work_mode = CAN_WORK_MD_NORMAL;
        break;
    case RT_CAN_MODE_LISEN:
        work_mode = CAN_WORK_MD_SILENT;
        break;
    case RT_CAN_MODE_LOOPBACK:
        work_mode = CAN_WORK_MD_ELB;
        break;
    case RT_CAN_MODE_LOOPBACKANLISEN:
        work_mode = CAN_WORK_MD_ELB_SILENT;
        break;
    default:
        work_mode = CAN_WORK_MD_NORMAL;
        break;
    }

    return work_mode;
}

static rt_err_t _can_config(struct rt_can_device *can, struct can_configure *cfg)
{
    rt_uint32_t baud_index;
    can_device *p_can_dev;
    rt_err_t rt_ret = RT_EOK;

    RT_ASSERT(can);
    RT_ASSERT(cfg);
    p_can_dev = (can_device *)rt_container_of(can, can_device, rt_can);
    RT_ASSERT(p_can_dev);

    p_can_dev->ll_init.u8WorkMode = _get_can_work_mode(cfg->mode);
    baud_index = _get_can_baud_index(cfg->baud_rate);
    p_can_dev->ll_init.stcBitCfg = g_baudrate_tab[baud_index].ll_sbt;

    /* init can */
    int32_t ret = CAN_Init(p_can_dev->instance, &p_can_dev->ll_init);
    if (ret != LL_OK)
    {
        rt_ret = RT_EINVAL;
    }
    else
    {
        /* 【2026-12-02】统一打开 RX/TX/ERR 中断：bus-off 依赖 ERR_INT 才能被
         * 发现并自动恢复（应用层 rt_device_open 只请求 INT_TX|INT_RX）。 */
        _can_irq_all_enable(p_can_dev);
    }
    (void)ret;

    return rt_ret;
}

static uint16_t _get_filter_idx(struct rt_can_filter_config *filter_cfg)
{
    uint16_t u16FilterSelected = 0;

    for (int i = 0; i < filter_cfg->count; i++)
    {
        if (filter_cfg->items[i].hdr != -1)
        {
            u16FilterSelected |= 1 << filter_cfg->items[i].hdr;
        }
    }

    for (int i = 0; i < filter_cfg->count; i++)
    {
        if (filter_cfg->items[i].hdr == -1)
        {
            for (int j = 0; j < FILTER_COUNT; j++)
            {
                if ((u16FilterSelected & 1 << j) == 0)
                {
                    filter_cfg->items[i].hdr = j;
                    u16FilterSelected |= 1 << filter_cfg->items[i].hdr;
                    break;
                }
            }
        }
    }

    return u16FilterSelected;
}

static rt_err_t _can_control(struct rt_can_device *can, int cmd, void *arg)
{
    can_device *p_can_dev;
    rt_uint32_t argval;
    struct rt_can_filter_config *filter_cfg;

    RT_ASSERT(can != RT_NULL);
    p_can_dev = (can_device *)rt_container_of(can, can_device, rt_can);
    RT_ASSERT(p_can_dev);

    switch (cmd)
    {
    case RT_DEVICE_CTRL_CLR_INT:
        argval = (rt_uint32_t) arg;
        switch (argval)
        {
        case RT_DEVICE_FLAG_INT_RX:
            CAN_IntCmd(p_can_dev->instance, CAN_INT_RX, DISABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_RX_BUF_WARN, DISABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_RX_BUF_FULL, DISABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_RX_OVERRUN, DISABLE);
            break;
        case RT_DEVICE_FLAG_INT_TX:
            CAN_IntCmd(p_can_dev->instance, CAN_INT_STB_TX, DISABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_PTB_TX, DISABLE);
            break;
        case RT_DEVICE_CAN_INT_ERR:
            CAN_IntCmd(p_can_dev->instance, CAN_INT_ERR_INT, DISABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_ARBITR_LOST, DISABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_ERR_PASSIVE, DISABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_BUS_ERR, DISABLE);
            break;
        default:
            break;
        }
        break;
    case RT_DEVICE_CTRL_SET_INT:
        argval = (rt_uint32_t) arg;
        switch (argval)
        {
        case RT_DEVICE_FLAG_INT_RX:
            CAN_IntCmd(p_can_dev->instance, CAN_INT_RX, ENABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_RX_BUF_WARN, ENABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_RX_BUF_FULL, ENABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_RX_OVERRUN, ENABLE);
            break;
        case RT_DEVICE_FLAG_INT_TX:
            CAN_IntCmd(p_can_dev->instance, CAN_INT_STB_TX, ENABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_PTB_TX, ENABLE);
            break;
        case RT_DEVICE_CAN_INT_ERR:
            CAN_IntCmd(p_can_dev->instance, CAN_INT_ERR_INT, ENABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_ARBITR_LOST, ENABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_ERR_PASSIVE, ENABLE);
            CAN_IntCmd(p_can_dev->instance, CAN_INT_BUS_ERR, ENABLE);
            break;
        default:
            break;
        }
        break;
    case RT_CAN_CMD_SET_FILTER:
        if (RT_NULL != arg)
        {
            filter_cfg = (struct rt_can_filter_config *)arg;

            if (filter_cfg->count == 0)
            {
                return -RT_EINVAL;
            }
            RT_ASSERT(filter_cfg->count <= FILTER_COUNT);

            /* get default filter */
            if (p_can_dev->ll_init.pstcFilter)
            {
                p_can_dev->ll_init.u16FilterSelect = _get_filter_idx(filter_cfg);
                for (int i = 0; i < filter_cfg->count; i++)
                {
                    p_can_dev->ll_init.pstcFilter[i].u32ID = filter_cfg->items[i].id & 0x1FFFFFFF;
                    /* rt-thread CAN mask, 1 mean filer, 0 mean ignore. *
                     * HDSC HC32 CAN mask, 0 mean filer, 1 mean ignore. */
                    p_can_dev->ll_init.pstcFilter[i].u32IDMask = (~filter_cfg->items[i].mask) & 0x1FFFFFFF;
                    switch (filter_cfg->items[i].ide)
                    {
                        case (RT_CAN_STDID):
                            p_can_dev->ll_init.pstcFilter[i].u32IDType = CAN_ID_STD;
                            break;
                        case (RT_CAN_EXTID):
                            p_can_dev->ll_init.pstcFilter[i].u32IDType = CAN_ID_EXT;
                            break;
                        default:
                            p_can_dev->ll_init.pstcFilter[i].u32IDType = CAN_ID_STD_EXT;
                            break;
                    }
                }
            }
            (void)CAN_Init(p_can_dev->instance, &p_can_dev->ll_init);
            break;
        }
    case RT_CAN_CMD_SET_MODE:
        argval = (rt_uint32_t) arg;
        if (argval != RT_CAN_MODE_NORMAL &&
                argval != RT_CAN_MODE_LISEN &&
                argval != RT_CAN_MODE_LOOPBACK &&
                argval != RT_CAN_MODE_LOOPBACKANLISEN)
        {
            return -RT_ERROR;
        }
        if (argval != p_can_dev->rt_can.config.mode)
        {
            p_can_dev->rt_can.config.mode = argval;
            _can_config(can, &p_can_dev->rt_can.config);
        }
        break;
    case RT_CAN_CMD_SET_BAUD:
        argval = (rt_uint32_t) arg;
        if (argval != CAN1MBaud &&
                argval != CAN800kBaud &&
                argval != CAN500kBaud &&
                argval != CAN250kBaud &&
                argval != CAN125kBaud &&
                argval != CAN100kBaud &&
                argval != CAN50kBaud  &&
                argval != CAN20kBaud  &&
                argval != CAN10kBaud)
        {
            return -RT_ERROR;
        }
        if (argval != p_can_dev->rt_can.config.baud_rate)
        {
            p_can_dev->rt_can.config.baud_rate = argval;
            _can_config(can, &p_can_dev->rt_can.config);
        }
        break;
    case RT_CAN_CMD_SET_PRIV:
        argval = (rt_uint32_t) arg;
        if (argval != RT_CAN_MODE_PRIV &&
                argval != RT_CAN_MODE_NOPRIV)
        {
            return -RT_ERROR;
        }
        if (argval != p_can_dev->rt_can.config.privmode)
        {
            p_can_dev->rt_can.config.privmode = argval;
            return _can_config(can, &p_can_dev->rt_can.config);
        }
        break;
    case RT_CAN_CMD_GET_STATUS:
    {
        struct rt_can_status *rt_can_stat = (struct rt_can_status *)arg;
        stc_can_error_info_t stcErr = {0};
        CAN_GetErrorInfo(p_can_dev->instance, &stcErr);
        rt_can_stat->rcverrcnt = stcErr.u8RxErrorCount;
        rt_can_stat->snderrcnt = stcErr.u8TxErrorCount;
        rt_can_stat->lasterrtype = stcErr.u8ErrorType;
        rt_can_stat->errcode = CAN_GetStatusValue(p_can_dev->instance);

    }
    break;
    default:
        break;

    }
    return RT_EOK;
}

static int _can_sendmsg(struct rt_can_device *can, const void *buf, rt_uint32_t box_num)
{
    struct rt_can_msg *pmsg = (struct rt_can_msg *) buf;
    stc_can_tx_frame_t stc_tx_frame = {0};
    int32_t ll_ret;

    RT_ASSERT(can != RT_NULL);
    can_device *p_can_dev = (can_device *)rt_container_of(can, can_device, rt_can);
    RT_ASSERT(p_can_dev);

    stc_tx_frame.u32ID = pmsg->id;
    if (RT_CAN_DTR == pmsg->rtr)
    {
        stc_tx_frame.RTR = 0;
    }
    else
    {
        stc_tx_frame.RTR = 1;
    }
    /* Set up the DLC */
    stc_tx_frame.DLC = pmsg->len & 0x0FU;
    /* Set up the IDE */
    stc_tx_frame.IDE = pmsg->ide;
    /* Set up the data field */
    rt_memcpy(&stc_tx_frame.au8Data, pmsg->data, sizeof(stc_tx_frame.au8Data));
    ll_ret = CAN_FillTxFrame(p_can_dev->instance, CAN_TX_BUF_PTB, &stc_tx_frame);
    if (ll_ret != LL_OK)
    {
        s_can_send_err++;      /* 计数保留，t_candbg 可查；不再打印 */
        (void)ll_ret;
        return RT_ERROR;
    }
    /* Request transmission */
    CAN_StartTx(p_can_dev->instance, CAN_TX_REQ_PTB);

    return RT_EOK;
}

static int _can_recvmsg(struct rt_can_device *can, void *buf, rt_uint32_t fifo)
{
    int32_t ll_ret;
    struct rt_can_msg *pmsg;
    stc_can_rx_frame_t ll_rx_frame;

    RT_ASSERT(can != RT_NULL);
    can_device *p_can_dev = (can_device *)rt_container_of(can, can_device, rt_can);
    RT_ASSERT(p_can_dev);

    pmsg = (struct rt_can_msg *) buf;
    /* get data */
    ll_ret = CAN_GetRxFrame(p_can_dev->instance, &ll_rx_frame);
    if (ll_ret != LL_OK)
        return -RT_ERROR;

    /* get id */
    if (0 == ll_rx_frame.IDE)
    {
        pmsg->ide = RT_CAN_STDID;
    }
    else
    {
        pmsg->ide = RT_CAN_EXTID;
    }
    pmsg->id = ll_rx_frame.u32ID;
    /* get type */
    if (0 == ll_rx_frame.RTR)
    {
        pmsg->rtr = RT_CAN_DTR;
    }
    else
    {
        pmsg->rtr = RT_CAN_RTR;
    }
    /* get len */
    pmsg->len = ll_rx_frame.DLC;
    /* get hdr */
    pmsg->hdr = 0;
    rt_memcpy(pmsg->data, &ll_rx_frame.au8Data, ll_rx_frame.DLC);

    return RT_EOK;
}

static const struct rt_can_ops _can_ops =
{
    _can_config,
    _can_control,
    _can_sendmsg,
    _can_recvmsg,
};

static void _can_isr(can_device *p_can_dev)
{
    stc_can_error_info_t stcErr;

    s_can_isr_cnt++;

    (void)CAN_GetErrorInfo(p_can_dev->instance, &stcErr);

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_BUS_OFF) == SET)
    {
        /* 【2026-12-02】bus-off：只置标志 + 唤醒恢复线程，不在 ISR 里重初始化。
         * 用 req 做"已排队"去抖，避免 bus-off 持续期间反复 release 信号量。 */
        rt_uint32_t idx = (rt_uint32_t)(p_can_dev - g_can_dev_array);

        if (idx < CAN_INDEX_MAX)
        {
            s_can_busoff_cnt[idx]++;
            if (s_can_busoff_req[idx] == 0U)
            {
                s_can_busoff_req[idx] = 1U;
                (void)rt_sem_release(&s_can_recover_sem);
            }
        }
    }
    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_ERR_INT) == SET)
    {
        /* ERROR. */
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_ERR_INT);
    }
    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_BUS_ERR) == SET)
    {
        /* BUS ERROR. */
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_BUS_ERR);
    }
    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_ERR_PASSIVE) == SET)
    {
        /* error-passive to error-active or error-active to error-passive. */
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_ERR_PASSIVE);
    }

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_RX_BUF_OVF) == SET)
    {
        /* RX overflow. */
        rt_hw_can_isr(&p_can_dev->rt_can, RT_CAN_EVENT_RXOF_IND);
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_RX_BUF_OVF);
    }

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_TX_BUF_FULL) == SET)
    {
        /* TX buffer full. */
    }

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_TX_ABORTED) == SET)
    {
        /* TX aborted. */
        s_isr_tx_aborted++;
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_TX_ABORTED);
    }

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_ARBITR_LOST) == SET)
    {
        s_isr_arb_lost++;
        rt_hw_can_isr(&p_can_dev->rt_can, RT_CAN_EVENT_TX_FAIL);
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_ARBITR_LOST);
    }

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_STB_TX) == SET)
    {
        /* STB transmitted. */
        s_isr_stb_tx++;
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_STB_TX);
        rt_hw_can_isr(&p_can_dev->rt_can, RT_CAN_EVENT_TX_DONE);
    }

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_PTB_TX) == SET)
    {
        /* PTB transmitted. */
        s_isr_ptb_tx++;
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_PTB_TX);
        rt_hw_can_isr(&p_can_dev->rt_can, RT_CAN_EVENT_TX_DONE);
    }

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_RX) == SET)
    {
        /* Received a frame. */
        s_isr_rx++;
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_RX);
        rt_hw_can_isr(&p_can_dev->rt_can, RT_CAN_EVENT_RX_IND);
    }

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_RX_BUF_WARN) == SET)
    {
        /* RX buffer warning. */
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_RX_BUF_WARN);
    }

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_RX_BUF_FULL) == SET)
    {
        /* RX buffer full. */
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_RX_BUF_FULL);
    }

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_RX_OVERRUN) == SET)
    {
        /* RX buffer overrun. */
        s_can_rx_ovr_cnt++;   /* 至少丢一帧：只计数，由 app_main 每秒汇总 */
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_RX_OVERRUN);
    }

    if (CAN_GetStatus(p_can_dev->instance, CAN_FLAG_TEC_REC_WARN) == SET)
    {
        /* TEC or REC reached warning limit. */
        CAN_ClearStatus(p_can_dev->instance, CAN_FLAG_TEC_REC_WARN);
    }

    if (CAN_TTC_GetStatus(p_can_dev->instance, CAN_TTC_FLAG_TIME_TRIG) == SET)
    {
        /* Time trigger interrupt. */
        CAN_TTC_ClearStatus(p_can_dev->instance, CAN_TTC_FLAG_TIME_TRIG);
    }

    if (CAN_TTC_GetStatus(p_can_dev->instance, CAN_TTC_FLAG_TRIG_ERR) == SET)
    {
        /* Trigger error interrupt. */
    }

    if (CAN_TTC_GetStatus(p_can_dev->instance, CAN_TTC_FLAG_WATCH_TRIG) == SET)
    {
        /* Watch trigger interrupt. */
        CAN_TTC_ClearStatus(p_can_dev->instance, CAN_TTC_FLAG_WATCH_TRIG);
    }
}
#if defined(BSP_USING_CAN1)
static void _can1_irq_handler(void)
{
    rt_interrupt_enter();
    _can_isr(&g_can_dev_array[CAN1_INDEX]);
    rt_interrupt_leave();
}
#endif

#if defined(BSP_USING_CAN2)
static void _can2_irq_handler(void)
{
    rt_interrupt_enter();
    _can_isr(&g_can_dev_array[CAN2_INDEX]);
    rt_interrupt_leave();
}
#endif

static void _can_clock_enable(void)
{
#if defined(HC32F4A0)
#if defined(BSP_USING_CAN1)
    FCG_Fcg1PeriphClockCmd(FCG1_PERIPH_CAN1, ENABLE);
#endif
#if   defined(BSP_USING_CAN2)
    FCG_Fcg1PeriphClockCmd(FCG1_PERIPH_CAN2, ENABLE);
#endif
#endif

#if defined(HC32F460)
#if defined(BSP_USING_CAN1)
    FCG_Fcg1PeriphClockCmd(FCG1_PERIPH_CAN, ENABLE);
#endif
#endif
}

static void _can_irq_config(void)
{
    struct hc32_irq_config irq_config;
#if defined(BSP_USING_CAN1)
    irq_config.irq_num = BSP_CAN1_IRQ_NUM;
    irq_config.int_src = CAN1_INT_SRC;
    irq_config.irq_prio = BSP_CAN1_IRQ_PRIO;
    /* register interrupt */
    hc32_install_irq_handler(&irq_config,
                             _can1_irq_handler,
                             RT_TRUE);
#endif
#if defined(BSP_USING_CAN2)
    irq_config.irq_num = BSP_CAN2_IRQ_NUM;
    irq_config.int_src = CAN2_INT_SRC;
    irq_config.irq_prio = BSP_CAN2_IRQ_PRIO;
    /* register interrupt */
    hc32_install_irq_handler(&irq_config,
                             _can2_irq_handler,
                             RT_TRUE);
#endif
}

extern rt_err_t rt_hw_board_can_init(CM_CAN_TypeDef *CANx);
extern void CanPhyEnable(void);
int rt_hw_can_init(void)
{
    struct can_configure rt_can_config  = CANDEFAULTCONFIG;
    int result = RT_EOK;
    uint32_t i = 0;

    rt_can_config.privmode = RT_CAN_MODE_NOPRIV;
    rt_can_config.ticks = 50;
#ifdef RT_CAN_USING_HDR
    rt_can_config.maxhdr = FILTER_COUNT;
#endif

    _can_irq_config();
    _can_clock_enable();
    CanPhyEnable();

    /* 【2026-12-02】bus-off 恢复线程（低优先级，只做重初始化） */
    for (i = 0; i < CAN_INDEX_MAX; i++)
    {
        s_can_busoff_cnt[i] = 0U;
        s_can_busoff_req[i] = 0U;
    }
    (void)rt_sem_init(&s_can_recover_sem, "can_rec", 0, RT_IPC_FLAG_FIFO);
    if (s_can_recover_tid == RT_NULL)
    {
        s_can_recover_tid = rt_thread_create("can_rec",
                                             _can_recover_entry, RT_NULL,
                                             CAN_RECOVER_STACK_SIZE,
                                             CAN_RECOVER_THREAD_PRIO, 10);
        if (s_can_recover_tid != RT_NULL)
        {
            rt_thread_startup(s_can_recover_tid);
        }
        else
        {
            rt_kprintf("[CAN] WARN: recover thread create failed\n");
        }
    }

    for (i = 0; i < CAN_INDEX_MAX; i++)
    {
        CAN_StructInit(&g_can_dev_array[i].ll_init);
        if (g_can_dev_array[i].ll_init.pstcFilter == RT_NULL)
        {
            g_can_dev_array[i].ll_init.pstcFilter = (stc_can_filter_config_t *)rt_malloc(sizeof(stc_can_filter_config_t) * FILTER_COUNT);
        }
        RT_ASSERT((g_can_dev_array[i].ll_init.pstcFilter != RT_NULL));

        rt_memset(g_can_dev_array[i].ll_init.pstcFilter, 0, sizeof(stc_can_filter_config_t) * FILTER_COUNT);
        g_can_dev_array[i].ll_init.pstcFilter[0].u32ID = 0U;
        g_can_dev_array[i].ll_init.pstcFilter[0].u32IDMask = 0x1FFFFFFF;
        g_can_dev_array[i].ll_init.pstcFilter[0].u32IDType = CAN_ID_STD_EXT;
        g_can_dev_array[i].ll_init.u16FilterSelect = CAN_FILTER1;
        g_can_dev_array[i].rt_can.config = rt_can_config;

        /* register CAN device */
        rt_hw_board_can_init(g_can_dev_array[i].instance);
        rt_hw_can_register(&g_can_dev_array[i].rt_can,
                           g_can_dev_array[i].init.name,
                           &_can_ops,
                           &g_can_dev_array[i]);
    }

    return result;
}

INIT_DEVICE_EXPORT(rt_hw_can_init);

#endif /* BSP_USING_CAN */

/************************** end of file ******************/
