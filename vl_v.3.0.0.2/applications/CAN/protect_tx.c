/**
 * @file    protect_tx.c
 * @brief   P4：0x18FF5858 保护故障调试帧
 *
 * 帧格式（DLC=8，100ms）：
 *   byte0~3  32 位故障位，小端（byte0 bit0 = bit0）
 *   byte4    最近一次新置位的 bit；0xFF = 无
 *   byte5    状态：0=NORMAL 1=RUNNING 2=STOPPING 3=STOPPED 4=LATCHED
 *   byte6    累计停机次数（饱和 255）
 *   byte7    alive，每帧 +1
 *
 * 默认关闭（PROTECT_CAN_DEBUG_ENABLE=0），台架固件再打开。
 */

#include "protect_tx.h"
#include "can_tx.h"
#include "../config/protect_cfg.h"
#include "../protect/protect_bits.h"
#include "../motor/foc/core/foc_run.h"

#include <rtthread.h>

#if PROTECT_CAN_DEBUG_ENABLE

static uint8_t s_alive = 0U;

static uint8_t protect_state(void)
{
    if (Protect_GetBits() != 0U) {
        return 3U;      /* STOPPED：已有停机故障位 */
    }
    if (Foc_Run_GetMode() == FOC_RUN_IDLE) {
        return 0U;      /* NORMAL */
    }
    return 1U;          /* RUNNING */
}

static void protect_tx_pack(can_tx_frame_t *frame)
{
    uint32_t bits = Protect_GetBits();

    frame->data[0] = (uint8_t)(bits & 0xFFU);
    frame->data[1] = (uint8_t)((bits >> 8) & 0xFFU);
    frame->data[2] = (uint8_t)((bits >> 16) & 0xFFU);
    frame->data[3] = (uint8_t)((bits >> 24) & 0xFFU);
    frame->data[4] = Protect_GetLastFault();
    frame->data[5] = protect_state();
    frame->data[6] = Protect_GetStopCount();
    frame->data[7] = s_alive++;
}

static const can_tx_entry_t s_protect_entry = {
    .name      = "protect",
    .id        = PRT_CAN_DEBUG_ID,
    .dlc       = 8U,
    .period_ms = 100U,
    .phase_ms  = 30U,
    .trig      = CAN_TX_TRIG_PERIODIC,
    .pack      = protect_tx_pack,
};

#endif /* PROTECT_CAN_DEBUG_ENABLE */

int protect_tx_init(void)
{
#if PROTECT_CAN_DEBUG_ENABLE
    return can_tx_register(&s_protect_entry);
#else
    rt_kprintf("[CAN-TX] protect debug frame 0x%08lX DISABLED (PROTECT_CAN_DEBUG_ENABLE=0)\r\n",
               (unsigned long)PRT_CAN_DEBUG_ID);
    return 0;
#endif
}
