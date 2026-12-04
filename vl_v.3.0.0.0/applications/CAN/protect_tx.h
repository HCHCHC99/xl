/**
 * @file    protect_tx.h
 * @brief   P4：0x18FF5858 保护调试帧（编译期开关 PROTECT_CAN_DEBUG_ENABLE）
 */
#ifndef __PROTECT_TX_H
#define __PROTECT_TX_H

#ifdef __cplusplus
extern "C" {
#endif

int protect_tx_init(void);

#ifdef __cplusplus
}
#endif

#endif /* __PROTECT_TX_H */
