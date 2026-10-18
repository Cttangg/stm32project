/**
 ******************************************************************************
 * @file    can.h
 * @brief   CAN 底层驱动 — 500kbps, 硬件过滤 + 收发环形队列 + 总线统计
 *
 * 设计:
 *   - 波特率固定 500kbps: APB1=36MHz, HAL Prescaler=9(→BRP=8), TS1=6TQ,
 *     TS2=1TQ → 8TQ/bit, tq=250ns, bit=2us, 采样点 87.5%
 *   - 11-bit 标准帧, 数据帧 (忽略远程帧/扩展帧)
 *   - 硬件过滤: 按节点号只接收 NMT/SYNC 广播 + RPDO1/RPDO2 + SDO 请求
 *   - RX: 中断 → 软件环形队列 (ISR 单生产者, 主循环单消费者)
 *   - TX: 直接写入空闲邮箱 (非阻塞)
 *   - 总线错误/Bus-Off: 统计 + 上报 (AutoBusOff 硬件自动恢复)
 *
 * 依赖: HAL_CAN (CubeMX MX_CAN_Init 已配置 GPIO/时钟)
 ******************************************************************************
 */
#ifndef __CAN_H
#define __CAN_H

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_RX_RING_SIZE   32

/* ========================================================================= */
/*  错误码                                                                    */
/* ========================================================================= */
typedef enum {
    CAN_OK            =  0,
    CAN_ERR_PARAM     = -1,
    CAN_ERR_INIT      = -2,
    CAN_ERR_TX        = -3,
    CAN_ERR_NOTREADY  = -4,
} CAN_Status;

/* ========================================================================= */
/*  帧                                                                        */
/* ========================================================================= */
typedef struct {
    uint32_t id;        /* 11-bit 标准 ID */
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t tick;      /* 接收时刻 (HAL_GetTick) */
} CAN_Frame;

/* ========================================================================= */
/*  统计                                                                      */
/* ========================================================================= */
typedef struct {
    uint32_t rx_frames;      /* 累计接收帧 */
    uint32_t tx_frames;      /* 累计发送帧 */
    uint32_t tx_fail;        /* 发送失败 (无空闲邮箱/错误) */
    uint32_t rx_dropped;     /* RX 队列溢出丢帧 */
    uint32_t busoff_count;   /* Bus-Off 次数 */
    uint32_t error_count;    /* 错误中断次数 */
    uint8_t  bus_off;        /* 当前 Bus-Off */
    uint8_t  error_passive;  /* 当前错误被动 */
    uint8_t  error_warning;  /* 当前错误警告 */
    uint8_t  tec;            /* 发送错误计数 */
    uint8_t  rec;            /* 接收错误计数 */
} CAN_Stats;

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */

/**
 * @brief 初始化 CAN (500kbps) + 过滤 + 启动 + 中断 (调用 MX_CAN_Init 之后)
 * @param node_id 本机节点号 (1~127), 决定硬件过滤接收的 COB-ID
 */
CAN_Status CAN_Init(uint8_t node_id);

/** @brief 重新配置硬件过滤 (运行时改节点号后调用) */
CAN_Status CAN_SetNodeFilter(uint8_t node_id);

/** @brief 发送标准数据帧 (非阻塞) */
CAN_Status CAN_Send(uint32_t id, const uint8_t *data, uint8_t len);

/** @brief RX 队列中待处理帧数 */
uint8_t CAN_Available(void);

/** @brief 从 RX 队列取一帧, 成功返回 1 */
uint8_t CAN_Read(CAN_Frame *out);

/** @brief 主动从 Bus-Off 恢复 (AutoBusOff 已开, 一般无需调用) */
void CAN_RecoverBusOff(void);

/** @brief 读取统计 (顺带刷新 ESR 派生的总线状态位) */
const CAN_Stats *CAN_GetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H */
