/**
 ******************************************************************************
 * @file    can_master.h
 * @brief   CAN 主站管理机制 (节点注册 / 心跳监管 / PDO 调度 / SDO 客户端 / EMCY)
 *
 * 角色: 上位机 = 主站. 周期下发 RPDO1, 收 TPDO1/EMCY/心跳, SDO 调参.
 * 双模式: 启动时探测从机 OD 0x2105; 支持连续模式则直接用连续角,
 *         否则回退"主站自行展开单圈角" (兼容 v1.1 从机).
 *
 * 全部静态内存, 非阻塞; CanMaster_Task() 由主循环周期调用.
 * 详见 docs/CAN_Bus_Management_Design.md
 ******************************************************************************
 */
#ifndef __CAN_MASTER_H
#define __CAN_MASTER_H

#include <stdint.h>
#include "can_bus.h"
#include "motor_profile.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/*  可调参数                                                                  */
/* ========================================================================= */
#ifndef CAN_MASTER_MAX_NODES
#define CAN_MASTER_MAX_NODES   8u      /* 节点表容量 */
#endif
#ifndef CAN_MASTER_TX_QUEUE
#define CAN_MASTER_TX_QUEUE    16u     /* 发送队列深度 */
#endif
#ifndef CAN_MASTER_SDO_DEPTH
#define CAN_MASTER_SDO_DEPTH   8u      /* SDO 请求队列深度 */
#endif
#ifndef CAN_MASTER_SDO_TIMEOUT_MS
#define CAN_MASTER_SDO_TIMEOUT_MS  50u
#endif
#ifndef CAN_MASTER_SDO_RETRIES
#define CAN_MASTER_SDO_RETRIES     3u
#endif

/* 发送优先级 (值越小越优先) */
#define CAN_TX_PRIO_CTRL   0u
#define CAN_TX_PRIO_SDO    1u
#define CAN_TX_PRIO_NMT    2u

/* ========================================================================= */
/*  节点状态 / 位置模式                                                       */
/* ========================================================================= */
typedef enum {
    CAN_NODE_OFFLINE = 0,   /* 从未/长时间无心跳 */
    CAN_NODE_BOOTUP,        /* 心跳 0x00 */
    CAN_NODE_PREOP,         /* 心跳 0x7F/0x04 */
    CAN_NODE_OP,            /* 心跳 0x05 */
    CAN_NODE_LOST,          /* 曾在线, 心跳/反馈超时 */
} CanNodeState;

typedef enum {
    CAN_POS_UNKNOWN = 0xFF,
    CAN_POS_WRAP    = 0,    /* 单圈卷绕 (v1.1) */
    CAN_POS_CONT    = 1,    /* 连续多圈 (v1.2) */
} CanPosMode;

/* ========================================================================= */
/*  节点静态配置                                                              */
/* ========================================================================= */
typedef struct {
    uint8_t     id;             /* 1~127 */
    const char *name;
    uint16_t    hb_period_ms;   /* 期望心跳周期 (0=不监管) */
    uint16_t    fb_period_ms;   /* 期望 TPDO1 周期 (0=不监管) */
    uint16_t    ctrl_period_ms; /* RPDO1 下发周期 */
    uint16_t    hb_timeout_ms;  /* 心跳超时 (0=自动 3×hb_period) */
    uint16_t    fb_timeout_ms;  /* 反馈超时 (0=自动 5×fb_period) */
    uint8_t     want_cont;      /* 1=希望从机切连续模式 (从机支持时) */
} CanNodeConfig;

/* ========================================================================= */
/*  节点运行态                                                                */
/* ========================================================================= */
typedef struct {
    CanNodeConfig cfg;

    CanNodeState state;
    CanPosMode   pos_mode;      /* 从机实际模式 (探测前 UNKNOWN) */
    uint8_t      mode_probed;   /* 已探测 0x2105 */
    uint8_t      sdo_inflight;  /* 该节点有 SDO 在途 */

    /* 心跳 / 反馈 */
    uint32_t last_hb_ms;
    uint32_t last_fb_ms;
    uint8_t  hb_state;
    uint16_t status_word;
    int16_t  vel_01dps;
    int32_t  pos_mdeg;          /* TPDO1 原始角 */
    int32_t  pos_prev_mdeg;     /* 上一次原始角 (unwrap 用) */
    int32_t  pos_cont_mdeg;     /* 主站侧连续角 */
    uint8_t  have_pos;
    uint8_t  fb_stale;          /* 1=反馈超时(仅告警, 不切断控制) */

    /* 故障 */
    uint16_t fault_code;
    uint16_t fault_reg;
    uint32_t emcy_count;

    /* 控制 */
    uint8_t  ctrl_active;       /* 周期下发 SET_ANGLE */
    int32_t  ctrl_target_mdeg;  /* 连续框里的目标 */
    uint16_t ctrl_seq;
    uint32_t next_ctrl_ms;

    /* 统计 */
    uint32_t tpdo1_count;
    uint32_t hb_count;
    uint32_t fb_lost_count;
    uint32_t sdo_ok;
    uint32_t sdo_err;
} CanNode;

/* ========================================================================= */
/*  SDO 结果 / 回调                                                           */
/* ========================================================================= */
typedef enum {
    CAN_SDO_OK = 0,
    CAN_SDO_ABORT_NOT_EXIST,
    CAN_SDO_ABORT_SUB,
    CAN_SDO_ABORT_READONLY,
    CAN_SDO_ABORT_RANGE,
    CAN_SDO_ABORT_TYPE,
    CAN_SDO_ABORT_OTHER,
    CAN_SDO_TIMEOUT,
    CAN_SDO_BUSY,
    CAN_SDO_ERROR,
} CanSdoResult;

typedef void (*CanSdoDone)(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                           CanSdoResult res, const uint8_t *data, uint8_t len);

typedef struct {
    void (*on_state)(void *ctx, CanNode *n, CanNodeState old_s, CanNodeState now);
    void (*on_tpdo1)(void *ctx, CanNode *n);
    void (*on_emcy)(void *ctx, CanNode *n, uint16_t code, uint16_t reg);
} CanMasterCallbacks;

/* ========================================================================= */
/*  主站实例                                                                  */
/* ========================================================================= */
typedef struct {
    uint32_t id;
    uint8_t  len;
    uint8_t  prio;
    uint8_t  data[8];
} CanTxItem;

typedef struct {
    uint8_t   in_use;
    uint8_t   sent;
    uint8_t   node;
    uint8_t   sub;
    uint8_t   len;      /* 1/2/4 */
    uint8_t   write;
    uint16_t  index;
    uint8_t   data[4];
    uint8_t   retries;
    uint32_t  deadline_ms;
    CanSdoDone done;
    void      *done_ctx;
} CanSdoReq;

typedef struct {
    CanPort port;

    CanMasterCallbacks cb;
    void    *ctx;

    CanNode  nodes[CAN_MASTER_MAX_NODES];
    uint8_t  node_count;

    /* TX 队列 */
    CanTxItem txq[CAN_MASTER_TX_QUEUE];
    uint8_t   tx_head, tx_tail, tx_count;

    /* SDO 队列 */
    CanSdoReq sdo[CAN_MASTER_SDO_DEPTH];
    uint8_t   sdo_head, sdo_tail, sdo_count;

    /* 统计 */
    uint32_t rx_frames, tx_dropped, tx_busy, rx_unknown;
    uint8_t  bus_off_last;
    uint32_t busoff_count;

    /* 未登记节点的心跳 ID (供 CLI scan 排查节点号配错) */
    uint8_t  seen_ids[16];
    uint8_t  seen_count;
} CanMaster;

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */
int  CanMaster_Init(CanMaster *m, const CanPortConfig *port_cfg,
                    const CanNodeConfig *nodes, uint8_t count,
                    const CanMasterCallbacks *cb, void *ctx);
void CanMaster_Task(CanMaster *m, uint32_t now_ms);

CanNode *CanMaster_Find(CanMaster *m, uint8_t node_id);
const char *CanMaster_StateStr(CanNodeState s);

/* 控制 */
void CanMaster_SendTarget(CanMaster *m, uint8_t node_id, int32_t target_mdeg);
void CanMaster_MoveTurns(CanMaster *m, uint8_t node_id, float turns);
void CanMaster_Enable(CanMaster *m, uint8_t node_id);
void CanMaster_Stop(CanMaster *m, uint8_t node_id);
void CanMaster_SendNmt(CanMaster *m, uint8_t cmd, uint8_t node_id);

/** @brief 读主站侧连续角 mdeg (未就绪返回 0) */
int32_t CanMaster_GetPosContMdeg(const CanMaster *m, uint8_t node_id);

/* SDO (异步). 返回 0 入队成功, 负值失败 (-1=无节点, -2=忙, -3=队列满) */
int CanMaster_SdoRead(CanMaster *m, uint8_t node_id, uint16_t index, uint8_t sub,
                      CanSdoDone done, void *done_ctx);
int CanMaster_SdoWrite(CanMaster *m, uint8_t node_id, uint16_t index, uint8_t sub,
                       const void *data, uint8_t len, CanSdoDone done, void *done_ctx);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_MASTER_H */
