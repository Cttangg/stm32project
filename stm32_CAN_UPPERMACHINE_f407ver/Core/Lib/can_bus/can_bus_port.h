/**
 ******************************************************************************
 * @file    can_bus_port.h
 * @brief   CAN 管理机制 - 平台移植层 (唯一与 STM32 HAL 耦合的接口)
 *
 * 职责:
 *   - 初始化 bxCAN: 自动位时序 (由 pclk + bitrate 计算) + 功能码块掩码过滤
 *   - 中断 → 软件环形队列 (ISR 单生产者, 主循环单消费者)
 *   - 非阻塞发送; 硬件自动重传 + 每邮箱 100ms watchdog 中止
 *   - 总线错误/Bus-Off 统计; 恢复在中断开启下有界执行并核对邮箱状态
 *
 * 移植: 换 FDCAN 芯片时, 只需另写一份同接口的后端, core/master 不改.
 ******************************************************************************
 */
#ifndef __CAN_BUS_PORT_H
#define __CAN_BUS_PORT_H

#include <stdint.h>
#include "main.h"
#include "can_bus_config.h"   /* 工程配置 (队列深度等), 须在所有默认值之前 */

#ifdef __cplusplus
extern "C" {
#endif

/* RX 环形队列长度 (主循环消费, 非阻塞) */
#ifndef CAN_BUS_RX_RING
#define CAN_BUS_RX_RING   64
#endif

/* ========================================================================= */
/*  帧 / 结果码 / 统计                                                        */
/* ========================================================================= */
typedef struct {
    uint32_t id;        /* 11-bit 标准 ID */
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t tick_ms;   /* 接收时刻 (CanPort_TickMs) */
} CanFrame;

typedef enum {
    CANPORT_OK        =  0,
    CANPORT_ERR_PARAM = -1,
    CANPORT_ERR_INIT  = -2,
    CANPORT_ERR_TX    = -3,
    CANPORT_BUSY      = -4,   /* 三个邮箱均忙: 暂时失败, 不是线路错误 */
} CanPortStatus;

typedef struct {
    uint32_t rx_frames;
    uint32_t tx_frames;     /* 成功进入邮箱 */
    uint32_t tx_done;       /* 硬件 TXOK 完成 */
    uint32_t tx_abort;      /* 仲裁丢失/发送错误/中止 */
    uint32_t tx_busy;       /* 无空闲邮箱 (暂时忙, 非错误) */
    uint32_t tx_fail;       /* 真实提交失败: HAL 错误/非法邮箱映射 */
    uint32_t tx_stuck_abort;/* 邮箱超时被中止 */
    uint32_t tx_callback_pending; /* 软件仍占用但硬件已空闲, 延后提交 */
    uint32_t tx_slot_race;  /* 提交瞬间捕捉到上一代完成, 同步回收 */
    uint32_t tx_abort_reclaim; /* 中止回调迟迟不到, 超时强制回收 */
    uint32_t recover_ok;    /* Bus-Off 恢复成功 */
    uint32_t recover_fail;  /* Bus-Off 恢复 HAL 失败 */
    uint32_t rx_dropped;    /* RX 软件队列溢出 */
    uint32_t rx_hw_overflow;/* 硬件 FIFO 溢出 */
    uint32_t busoff_count;
    uint32_t error_count;   /* 错误中断次数 */
    uint8_t  bus_off;
    uint8_t  error_passive;
    uint8_t  error_warning;
    uint8_t  tec;
    uint8_t  rec;
} CanPortStats;

/* ========================================================================= */
/*  配置 (每工程一份)                                                         */
/* ========================================================================= */
typedef struct {
    CAN_HandleTypeDef *hcan;        /* CubeMX 生成, 如 &hcan1 */
    uint32_t pclk_hz;               /* CAN 所在 APB 时钟 (F407 APB1 = 42MHz) */
    uint32_t bitrate;               /* 目标波特率, 如 500000 */
    uint8_t  slave_start_bank;      /* F4 双 CAN: CAN2 起始 bank (单 CAN = 14) */
    const uint8_t *func_blocks;     /* 允许接收的功能码(高4位)块列表 */
    uint8_t  func_block_count;
} CanPortConfig;

/* 每个硬件邮箱独立计时, 不能用“任一邮箱忙”代表单个请求卡死 */
#define CANPORT_TX_SLOTS 3

typedef struct {
    uint8_t  used;            /* 软件仍拥有该邮箱 (含完成/中止回调未处理) */
    uint8_t  aborting;        /* AbortTxRequest 已发出, 等中止回调 */
    uint8_t  tag;
    uint16_t gen;             /* 本槽提交世代, 每次提交递增 (0 保留) */
    uint32_t since_ms;        /* 本邮箱本次请求提交时刻 */
    uint32_t abort_ms;        /* 进入 aborting 的时刻 */
} CanPortTxSlot;

/* ========================================================================= */
/*  实例                                                                      */
/* ========================================================================= */
typedef struct CanPort {
    CAN_HandleTypeDef *hcan;
    CanPortStats       stats;

    volatile uint16_t  head;
    volatile uint16_t  tail;
    CanFrame           rx[CAN_BUS_RX_RING];

    CanPortTxSlot      tx_slot[CANPORT_TX_SLOTS];
    uint16_t           tx_gen;   /* 提交世代发生器 */
} CanPort;

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */

/** @brief 初始化 bxCAN (位时序 + 过滤 + 启动 + 中断); 须在 MX_CANx_Init 之后 */
CanPortStatus CanPort_Init(CanPort *p, const CanPortConfig *cfg);

/** @brief 发送标准数据帧 (非阻塞, 单次发送) */
CanPortStatus CanPort_Send(CanPort *p, uint32_t id, const uint8_t *data, uint8_t len);

/** @brief 带标签发送, 标签仅用于邮箱驻留诊断 */
CanPortStatus CanPort_SendTagged(CanPort *p, uint32_t id, const uint8_t *data,
                                 uint8_t len, uint8_t tag);

/** @brief 从 RX 队列取一帧, 成功返回 1 */
uint8_t CanPort_Poll(CanPort *p, CanFrame *out);

/** @brief RX 队列待处理帧数 */
uint16_t CanPort_Available(const CanPort *p);

/** @brief 读取统计 (顺带刷新 ESR 派生的总线状态位) */
const CanPortStats *CanPort_GetStats(CanPort *p);

/** @brief 主动从 Bus-Off 恢复 (AutoBusOff 已开, 一般无需调用) */
void CanPort_RecoverBusOff(CanPort *p);

/** @brief 中止所有在途邮箱 (Bus-Off; 不用于单节点 Stop) */
void CanPort_AbortTx(CanPort *p);

/** @brief 只中止 tag 匹配的在途邮箱 (按节点/事务, 不影响其它轴) */
void CanPort_AbortTag(CanPort *p, uint8_t tag);

/** @brief 邮箱卡死监控: 超过 100ms 仍有帧未完成则中止并计数 */
void CanPort_TxWatchdog(CanPort *p, uint32_t now_ms);

/** @brief 时间基准 (默认 HAL_GetTick; 移植/RTOS 可替换) */
uint32_t CanPort_TickMs(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_BUS_PORT_H */
