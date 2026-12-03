/**
 ******************************************************************************
 * @file    can_group.h
 * @brief   CAN v1.5 组同步管理层 (阶段 1: GROUP_PTP)
 *
 * 目标: 多个 v1.5 节点先预装载目标 (RPDO1 + STAGE_SYNC), 全部回复 READY 后,
 *       主站广播 SYNC COMMIT, 节点才同时开始执行。
 *
 * 说明:
 *   - 节点 ID 始终唯一; 组通过 group_id + SYNC 广播实现。
 *   - 组成员要求 v1.5, 不提供旧版本启动兼容流程。
 *   - GROUP_TRACKING (公共轨迹/交叉修正) 为后续阶段, 本模块暂不实现。
 ******************************************************************************
 */
#ifndef __CAN_GROUP_H
#define __CAN_GROUP_H

#include <stdbool.h>
#include <stdint.h>
#include "can_master.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef CAN_GROUP_MAX_MEMBERS
#define CAN_GROUP_MAX_MEMBERS 4u
#endif

typedef enum {
    CAN_GROUP_IDLE = 0,
    CAN_GROUP_CONFIG,
    CAN_GROUP_PREPARING,
    CAN_GROUP_COMMITTING,
    CAN_GROUP_ARMED,
    CAN_GROUP_RUNNING,
    CAN_GROUP_COMPLETE,
    CAN_GROUP_FAULT,
} CanGroupState;

typedef enum {
    CAN_GROUP_STOP_NONE = 0,
    CAN_GROUP_STOP_USER,
    CAN_GROUP_STOP_PREPARE_TIMEOUT,
    CAN_GROUP_STOP_COMMIT_TIMEOUT,
    CAN_GROUP_STOP_STARTUP_TIMEOUT,
    CAN_GROUP_STOP_RESET_TIMEOUT,
    CAN_GROUP_STOP_ACK_REJECTED,
    CAN_GROUP_STOP_NODE_FAULT,
    CAN_GROUP_STOP_LINK_LOST,
    CAN_GROUP_STOP_HEARTBEAT_LOST,
    CAN_GROUP_STOP_FEEDBACK_LOST,
    CAN_GROUP_STOP_RUN_TIMEOUT,
    CAN_GROUP_STOP_SYNC_ERROR,
    CAN_GROUP_STOP_COMPLETE,
} CanGroupStopReason;

/* 组故障首发上下文 (环形日志, 诊断用) */
#define CAN_GROUP_FAULT_SRC_TASK   1u
#define CAN_GROUP_FAULT_SRC_ACK    2u
#define CAN_GROUP_FAULT_SRC_RESET  3u
#define CAN_GROUP_FAULT_SRC_USER   4u

#ifndef CAN_GROUP_FAULT_LOG_DEPTH
#define CAN_GROUP_FAULT_LOG_DEPTH 4u
#endif

typedef struct {
    uint32_t ms;
    uint16_t seq;
    uint8_t  reason;       /* CanGroupStopReason */
    uint8_t  source;       /* CAN_GROUP_FAULT_SRC_* */
    uint8_t  node;         /* 0=组级, 否则成员 ID */
    uint8_t  ack;          /* SYNC_ACK status; 0xFF=不是 ACK 触发 */
    uint8_t  group_state;  /* 故障前组状态 */
    uint8_t  node_state;   /* 触发时刻成员 aggregate state */
    uint8_t  nmt_state;    /* 触发时刻成员 NMT 状态 */
    uint8_t  hb_stale;     /* 触发时刻成员心跳超时标志 */
    uint16_t fault_code;   /* 成员 fault_code */
    uint16_t status_word;  /* 成员 TPDO1 状态字 */
    uint32_t hb_age_ms;    /* 成员心跳年龄 */
    uint32_t hb_count;     /* 成员心跳累计 */
    uint32_t fb_age_ms;    /* 成员反馈年龄 */
    int32_t  pos0, pos1;   /* 两成员 pos_cont (单成员时 pos1=0) */
    int32_t  sync_err;     /* 当前原始角度差 (未做机械坐标) */
} CanGroupFaultLog;

typedef struct {
    CanMaster *m;
    uint8_t  group_id;
    uint8_t  members[CAN_GROUP_MAX_MEMBERS];
    uint8_t  count;

    CanGroupState     state;
    CanGroupStopReason stop_reason;
    uint8_t  fault_latched;

    uint16_t seq;
    int32_t  targets[CAN_GROUP_MAX_MEMBERS]; /* 连续角 mdeg, 按 members 顺序 */
    uint8_t  ready_mask;
    uint8_t  committed_mask;    /* 已回 COMMITTED 的成员 */
    uint8_t  cfg_mask;          /* 1=0x2110 已写/已判定不支持 */
    uint8_t  unsupported_mask;  /* 1=非 v1.5 / 无同步能力 */

    /* COMMITTED 全到后, 等本次 COMMIT 之后的新健康反馈再 RUNNING。 */
    uint8_t  startup_pending;   /* 1=已全部 COMMITTED, 等提交后运行反馈 */
    uint32_t startup_deadline_ms;
    uint32_t startup_commit_ms; /* 全部 COMMITTED 的主站时刻 */
    uint32_t startup_fb_base[CAN_GROUP_MAX_MEMBERS];

    uint32_t prepare_timeout_ms; /* 默认 1000 */
    uint32_t commit_timeout_ms;  /* 默认 1000 (COMMITTING 超时) */
    uint32_t startup_timeout_ms; /* 默认 500 (COMMIT 后运行反馈确认超时) */
    uint32_t commit_retry_ms;    /* 默认 20 (COMMIT 重发周期) */
    uint32_t run_timeout_ms;     /* 默认 60000 */
    uint32_t deadline_ms;
    uint32_t commit_ms;
    uint32_t commit_tx_ms;       /* 上次发 COMMIT 的时刻 */
    uint8_t  stop_on_hb_stale;   /* 0=心跳超时只降级; 1=立即停组 */
    uint8_t  hb_stale_mask;      /* 当前心跳降级的成员 */

    uint8_t  reset_pending;      /* 可靠 group reset: NMT Reset+Start 重发中 */
    uint8_t  reset_phase;        /* 0=等待 Reset 确认, 1=等待 Start 确认 */
    uint32_t reset_timeout_ms;   /* 默认 1000 */
    uint32_t reset_settle_ms;    /* 默认 400: 复位后等待稳定再判定 */
    uint32_t reset_start_ms;
    uint32_t reset_tx_ms;
    uint32_t reset_deadline_ms;
    int32_t  complete_tol_mdeg;  /* 完成判定容差, 默认 2000 (2.0°) */
    float    complete_vel_dps;   /* 完成判定速度阈值, 默认 5°/s */

    int32_t  sync_err_mdeg;      /* pos[0]-pos[1] (仅 2 成员诊断) */
    int32_t  sync_err_limit_mdeg;/* 硬停阈值, 0=禁用 */
    uint8_t  sync_err_valid;

    CanGroupFaultLog fault_log[CAN_GROUP_FAULT_LOG_DEPTH];
    uint8_t  fault_log_count;
    uint8_t  fault_log_head;
    uint8_t  fault_ctx_source;
    uint8_t  fault_ctx_node;
    uint8_t  fault_ctx_ack;
    uint8_t  fault_ctx_valid;
} CanGroup;

/** @brief 初始化组 (成员可为空, 之后用 CanGroup_SetMembers) */
bool CanGroup_Init(CanGroup *g, CanMaster *m, uint8_t group_id,
                   const uint8_t *member_ids, uint8_t count);

/** @brief 重设成员并清配置状态 (运行中拒绝) */
bool CanGroup_SetMembers(CanGroup *g, const uint8_t *member_ids, uint8_t count);

/** @brief 向成员写 group_id (0x2110), 异步; 由 Task 自动重试 */
void CanGroup_Configure(CanGroup *g);

/**
 * @brief GROUP_PTP: 预装载绝对目标 (按 members 顺序), 等 READY 后 COMMIT
 * @return true=已进入 PREPARING; false=成员/能力/配置不满足
 */
bool CanGroup_MovePTP(CanGroup *g, const int32_t *targets_mdeg, uint32_t now_ms);

/** @brief GROUP_PTP 相对圈数版本 (按 members 顺序, NULL=不动) */
bool CanGroup_MoveTurns(CanGroup *g, const float *turns, uint32_t now_ms);

/** @brief 组停: 广播 GROUP_STOP + 每个成员单轴 STOP (冗余) */
void CanGroup_Stop(CanGroup *g, CanGroupStopReason reason, uint32_t now_ms);

/** @brief 清故障锁存, 回到 IDLE */
void CanGroup_Reset(CanGroup *g);

/** @brief 主循环调用: 配置、超时、成员健康、完成判定、同步误差记录 */
void CanGroup_Task(CanGroup *g, uint32_t now_ms);

/** @brief 由 CanMaster 的 on_sync_ack 回调转发 */
void CanGroup_OnSyncAck(CanGroup *g, CanNode *n, uint8_t group, uint16_t seq,
                        uint8_t status);

const char *CanGroup_StateStr(CanGroupState s);
const char *CanGroup_StopStr(CanGroupStopReason r);
const char *CanGroup_FaultSrcStr(uint8_t source);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_GROUP_H */
