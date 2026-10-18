/**
 ******************************************************************************
 * @file    can_bus_config.h
 * @brief   CAN 管理机制 - 本工程配置 (移植时只改这里 + main.c 的节点表)
 *
 * 通过宏覆盖 can_master.h / can_bus_port.h 的默认值.
 ******************************************************************************
 */
#ifndef __CAN_BUS_CONFIG_H
#define __CAN_BUS_CONFIG_H

/* ── 队列深度 ── */
#define CAN_BUS_RX_RING          64u    /* RX 环形队列 (帧) */
#define CAN_MASTER_TX_QUEUE      16u    /* 发送优先级队列 */
#define CAN_MASTER_SDO_DEPTH     8u     /* SDO 请求槽 */
#define CAN_MASTER_MAX_NODES     8u     /* 节点表容量 (5~8 台) */

/* ── SDO 客户端 ── */
#define CAN_MASTER_SDO_TIMEOUT_MS  50u  /* 单次超时 */
#define CAN_MASTER_SDO_RETRIES     3u   /* 重试次数 */

/* ── 物理层 ── */
/* CAN1 在 APB1 = 42MHz; 目标 500kbps. 位时序由 CanPort_Init 自动算:
   42MHz / 6 / 14TQ = 500k (采样点 85.7%) */
#define CAN_APP_PCLK_HZ          42000000u
#define CAN_APP_BITRATE          500000u

/* F407 双 CAN: CAN2 从 bank 14 开始, CAN1 用 0~13 */
#define CAN_APP_SLAVE_START_BANK 14u

#endif /* __CAN_BUS_CONFIG_H */
