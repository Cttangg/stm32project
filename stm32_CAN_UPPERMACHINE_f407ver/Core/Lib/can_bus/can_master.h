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
#ifndef CAN_MASTER_RX_BUDGET
#define CAN_MASTER_RX_BUDGET       32u    /* 单次 Task 最多消费的 RX 帧 */
#endif
#ifndef CAN_MASTER_STOP_RESERVE
#define CAN_MASTER_STOP_RESERVE    1u     /* 普通命令不得占用的 STOP 保留槽 */
#endif
#ifndef CAN_MASTER_PROFILE_RETRIES
#define CAN_MASTER_PROFILE_RETRIES 3u
#endif
#ifndef CAN_MASTER_IDLE_KEEPALIVE_MS
#define CAN_MASTER_IDLE_KEEPALIVE_MS 20u  /* 空闲会话 NOP 周期: < 从机 TRACKING 参考超时 */
#endif
#ifndef CAN_MASTER_MAX_RPM
#define CAN_MASTER_MAX_RPM         100000.0f
#endif

/* 发送优先级 (值越小越优先): STOP 最高且保留容量, SDO 不得挤掉它 */
#define CAN_TX_PRIO_STOP   0u
#define CAN_TX_PRIO_NMT    1u
#define CAN_TX_PRIO_CTRL   2u
#define CAN_TX_PRIO_SDO    3u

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

/* 运动请求失败原因 (异步 SDO 失败/非法输入等, CLI 可见) */
typedef enum {
    CAN_MOTION_ERR_NONE = 0,
    CAN_MOTION_ERR_PARAM,
    CAN_MOTION_ERR_SPEED_SDO,
    CAN_MOTION_ERR_QUEUE,
    CAN_MOTION_ERR_GROUP_BUSY,
} CanMotionErr;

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
    uint8_t     want_profile;   /* 启动写 0x2107: 0=云台 1=龙门 0xFF=不设置 */
    uint8_t     session_keepalive; /* 1=空闲/停止后仍周期 NOP 保活主站会话 */
} CanNodeConfig;

/* ========================================================================= */
/*  节点运行态                                                                */
/* ========================================================================= */
typedef struct {
    CanNodeConfig cfg;
    void *owner;                /* 所属 CanMaster (回调需要停运动时使用) */

    CanNodeState state;
    CanPosMode   pos_mode;      /* 从机实际模式 (探测前 UNKNOWN) */
    uint8_t      mode_probed;   /* 已探测 0x2105 */
    uint32_t     proto_ver;     /* 0x1018.3 协议版本, 0=未知 */
    uint8_t      ver_probed;    /* 已探测版本 */
    uint8_t      profile_verify_step;
    uint8_t      profile_set;   /* 已写 want_profile (0x2107) */
    uint16_t     sync_cap;      /* 0x2111 同步能力 (v1.4) */
    uint8_t      sync_cap_probed;
    uint8_t      sync_cap_retry;/* 探测失败重试计数 */
    uint8_t      group_id;      /* 已写入的 0x2110 组号 */
    uint8_t      group_cfg_done;/* 组号配置完成 */
    uint8_t      group_mode_done;/* 已写 0x210C=0 (PTP) */
    uint32_t     motion_params_revision; /* 速度/加速度/测速限幅/profile写入意图代次 */
    uint8_t      sdo_inflight;  /* 该节点有 SDO 在途 */

    /* 心跳 / 反馈 (NMT 状态与通信健康分离) */
    uint32_t last_hb_ms;
    uint32_t last_fb_ms;
    uint8_t  last_hb_valid;     /* 显式时间戳有效位, 避免 0 与 tick>INT32_MAX 比较 */
    uint8_t  last_fb_valid;
    uint8_t  hb_state;          /* 最新心跳原始状态字节 */
    CanNodeState nmt_state;     /* 最近有效心跳给出的 NMT 状态 */
    uint8_t  hb_stale;          /* 心跳超时, 独立于 TPDO1 */
    uint32_t hb_stale_events;
    uint16_t status_word;
    int16_t  vel_01dps;         /* TPDO1 原始 LSB */
    float    vel_dps;           /* 按协议版本换算后的角速度 (°/s) */
    int32_t  pos_mdeg;          /* TPDO1 原始角 */
    int32_t  pos_prev_mdeg;     /* 上一次原始角 (unwrap 用) */
    int32_t  pos_cont_mdeg;     /* 主站侧连续角 */
    uint8_t  have_pos;
    uint8_t  fb_stale;          /* 1=反馈超时(仅告警, 不切断控制) */
    uint32_t position_epoch;    /* 位置参考代次: BOOTUP / 成功模式切换递增 */
    uint32_t rpdo_submit_count; /* 实际进入硬件邮箱的 RPDO1 数量 (非软件排队) */
    uint32_t rpdo_enable_submit_count;  /* 实际提交的 ENABLE 数 */
    uint32_t rpdo_setangle_submit_count;/* 实际提交的 SET_ANGLE 数 */
    uint8_t  last_rpdo_cmd;     /* 最近真正提交的 RPDO1 命令字 (诊断) */
    uint16_t last_rpdo_seq;     /* 最近真正提交的 RPDO1 SEQ (诊断) */
    uint32_t last_rpdo_submit_ms;/* 最近真正提交的 RPDO1 时刻 (诊断) */
    uint8_t  last_rpdo_submit_valid; /* RPDO1 提交时间戳有效 (tick=0 也不混淆) */
    uint32_t keepalive_tx;      /* 空闲会话 NOP 实际入队次数 */
    uint32_t last_enable_submit_ms;   /* 最近实际提交 ENABLE 的时刻 */
    uint32_t last_enable_motion_gen;  /* 该 ENABLE 所属运动代次 */
    uint16_t last_enable_seq;
    uint8_t  last_setangle_submit_valid; /* 最近 SET_ANGLE 记录有效 (tick=0 也不混淆) */
    uint32_t last_setangle_submit_ms; /* 最近实际提交 SET_ANGLE 的时刻 */
    uint32_t last_setangle_motion_gen;/* 该 SET_ANGLE 所属运动代次 */
    int32_t  last_setangle_target_mdeg;/* 该 SET_ANGLE 的目标 */
    uint16_t last_setangle_seq;       /* 该 SET_ANGLE 的 SEQ (组请求用) */

    /* 故障 */
    uint16_t fault_code;
    uint16_t fault_reg;
    uint16_t last_emcy_code;     /* 最近一次非零 EMCY (锁存, 诊断) */
    uint16_t last_emcy_reg;
    uint32_t emcy_count;
    uint8_t first_emcy_valid; /* 当前INIT会话首次非0x4002故障 */
    uint16_t first_emcy_code,first_emcy_reg;
    uint32_t first_emcy_ms;

    /* 控制: 目标只在变化时下发一次, 其余周期发 NOP 保活 (让从机自己跑) */
    uint8_t  ctrl_active;       /* 1=周期发送 (SET_ANGLE 或 NOP) */
    int32_t  ctrl_target_mdeg;  /* 最终目标 (连续框) */
    uint8_t  ctrl_pending;      /* 需要发送 SET_ANGLE */
    uint8_t  ctrl_repeat;       /* SET_ANGLE 额外重发次数 (抗丢帧) */
    uint8_t  have_sent;         /* 目标已下发过 */
    uint8_t  pid_off_cnt;       /* 连续看到从机 PID 关闭的 TPDO 数 (自愈用) */
    int32_t  pending_target_mdeg; /* 等 max_speed SDO 写完后下发的目标 */
    uint8_t  pending_target;
    uint32_t pending_target_gen;  /* 待生效目标所属运动代次 */
    uint32_t motion_gen;          /* 运动代次: Stop/BOOTUP/新目标递增 */
    uint8_t  group_owned;         /* 1=组运动占用, 单轴命令/自愈被抑制 */
    uint8_t  stop_pending;        /* 1=本地已停, DISABLE 仍等待入队 */
    uint8_t  motion_err;          /* CanMotionErr: 最近一次运动失败原因 */
    uint32_t motion_err_count;
    uint8_t  profile_retry;       /* profile 写失败重试计数 */
    uint8_t  profile_failed;      /* 有界重试耗尽, 不再自动重写 */
    uint8_t  profile_manual;      /* 用户显式 profile 写入, 自动逻辑不得覆盖 */
    uint32_t profile_next_ms;
    uint8_t  mode_pending;        /* 显式 mode 写已入队, ACK 前禁止相对运动 */
    uint16_t ctrl_seq;
    uint16_t motion_seq;       /* v1.5: 同一动作的重试始终使用同一序号 */
    uint16_t motion_ack_seq;
    uint8_t  motion_ack_status;
    uint8_t  motion_ack_valid;
    uint32_t motion_ack_ms;
    uint32_t next_ctrl_ms;
    uint32_t next_keepalive_ms;  /* 空闲会话 NOP 下一次入队时刻 */
    uint32_t ctrl_tx;           /* 已下发的控制帧数 (诊断) */
    uint8_t  last_cmd;          /* 最近下发的 RPDO1 命令字 */
    uint32_t last_tx_ms;        /* 最近一次控制帧时刻 (诊断) */
    uint32_t max_gap_ms;        /* 相邻控制帧最大间隔 (诊断) */

    /* 统计 */
    uint32_t tpdo1_count;
    uint32_t pos_updates;       /* TPDO1 引起 pos_cont 实际变化的次数 */
    uint32_t hb_count;
    uint32_t hb_invalid_count;  /* 非法心跳状态 (未按 OP 处理) */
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
    void (*on_sync_ack)(void *ctx, CanNode *n, uint8_t group, uint16_t seq, uint8_t status);
} CanMasterCallbacks;

/* ========================================================================= */
/*  主站实例                                                                  */
/* ========================================================================= */
typedef struct {
    uint32_t id;
    uint8_t  len;
    uint8_t  prio;
    uint8_t  critical;   /* 1=关键命令, 队满时可驱逐低优先级旧项 */
    uint8_t  is_sdo;     /* 1=SDO 请求, 用于实际进入邮箱后再计时 */
    uint32_t token;      /* SDO 事务唯一令牌 (0=非 SDO) */
    uint8_t  data[8];
} CanTxItem;

typedef struct {
    uint8_t   in_use;
    uint8_t   sent;     /* 已实际提交到邮箱 */
    uint8_t   queued;   /* 已进入软件发送队列, 等待 tx_pump */
    uint8_t   node;
    uint8_t   sub;
    uint8_t   len;      /* 1/2/4 */
    uint8_t   write;
    uint16_t  index;
    uint8_t   data[4];
    uint8_t   retries;
    uint32_t  token;        /* 本代请求的发送令牌 */
    uint32_t  deadline_ms;  /* sent 后等待响应的期限 */
    uint32_t  next_attempt_ms;
    uint32_t  queued_ms;    /* 进入软件队列的时刻 (非发送计时) */
    CanSdoDone done;
    void      *done_ctx;
} CanSdoReq;

typedef struct {
    CanPort port;

    /* 应用启动后显式启用；纯协议模块的独立调用者可不启用此屏障。 */
    struct {
        uint8_t required, state, cursor, field, pending, ack_mask, verified_mask;
        uint8_t retries, fault_node;
        int8_t error;
        uint16_t cookie;
        uint8_t failed_from;
        uint16_t failed_code,failed_reg,failed_status;
        uint32_t failed_at;
        uint32_t session, started, deadline, last_tx;
        uint32_t old_session[CAN_MASTER_MAX_NODES];
        uint32_t epoch[CAN_MASTER_MAX_NODES], ack_ms[CAN_MASTER_MAX_NODES];
    } session;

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

    /* 组占用权: 由 CanGroup 在 PREPARING/COMMITTING/RUNNING 期间取得 */
    uint8_t  group_active;
    uint8_t  group_member_mask;   /* 按 nodes[] 下标置位 */
    uint8_t  stop_pending_mask;   /* 按 nodes[] 下标置位: DISABLE 待重试 */

    /* 统计 */
    uint32_t rx_frames, tx_dropped, tx_busy, tx_error, rx_unknown;
    uint32_t tx_cancelled;     /* 其中: STOP/BOOTUP/取消造成的软件队列移除 */
    uint32_t tx_overflow;      /* 其中: 队列满且无法驱逐造成的丢弃 */
    uint32_t sdo_token_seq;    /* SDO 事务令牌发生器 */
    uint32_t stop_retry;       /* STOP 入队失败后的重试次数 */
    uint8_t  nmt_stop_pending; /* 广播 NMT STOP/PREOP/RESET 待重试 (node=0) */
    uint8_t  nmt_stop_cmd;
    uint8_t  nmt_stop_node;
    uint8_t  nmt_node_pending_mask; /* 按 nodes[] 下标: 逐节点 NMT 停机待重试 */
    uint8_t  nmt_node_pending_cmd[CAN_MASTER_MAX_NODES];
    uint8_t  bus_off_last;
    uint32_t busoff_count;
    uint32_t next_bus_feed_ms; /* v1.5: 全总线保活调度 */
    uint32_t last_bus_feed_ms;
    uint8_t  bus_feed_valid;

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
typedef enum {
    CAN_SESSION_OFF=0, CAN_SESSION_STOPPING, CAN_SESSION_CONFIG,
    CAN_SESSION_READ, CAN_SESSION_ACK, CAN_SESSION_VERIFY,
    CAN_SESSION_READY, CAN_SESSION_FAILED
} CanSessionState;
int CanMaster_RequestInit(CanMaster *m, uint32_t now_ms);
uint8_t CanMaster_SessionReady(const CanMaster *m);
uint8_t CanMaster_SessionBusy(const CanMaster *m);
const char *CanMaster_SessionStateName(const CanMaster *m);
const char *CanMaster_SessionFailureStateName(const CanMaster *m);
/* 新INIT及其ACK后静止反馈可作为停止证据，不依赖旧DISABLE报文记录。 */
uint8_t CanMaster_StoppedByInitAfter(const CanMaster *m,uint32_t since_ms);

CanNode *CanMaster_Find(CanMaster *m, uint8_t node_id);
uint8_t CanMaster_ConfigReady(const CanNode *n);
const char *CanMaster_StateStr(CanNodeState s);

/* 控制 */
int CanMaster_SendTarget(CanMaster *m, uint8_t node_id, int32_t target_mdeg);
/** @brief v1.5 中途修改最大速度 (deg/s), 保留目标/动作序号/当前速度 */
int CanMaster_UpdateSpeed(CanMaster *m, uint8_t node_id, float max_dps);
int CanMaster_MoveTurns(CanMaster *m, uint8_t node_id, float turns);

/**
 * @brief 纯开环速度 (关闭从机 PID, 直接给步进速度)
 * @param dps  °/s, 带符号; 0=停; 之后主站自动 NOP 保活
 */
int CanMaster_SetOpenLoopDps(CanMaster *m, uint8_t node_id, float dps);

/**
 * @brief 相对转动 + 可选转速上限 (主站侧速度受限轨迹)
 * @param turns 带符号圈数 (+=正转/CCW, -=反转/CW)
 * @param rpm   转速 (圈/分); <=0 表示不限速 (直接下发目标)
 */
int CanMaster_MoveTurnsRpm(CanMaster *m, uint8_t node_id, float turns, float rpm);
int CanMaster_Enable(CanMaster *m, uint8_t node_id);
int CanMaster_Stop(CanMaster *m, uint8_t node_id);
int CanMaster_SendNmt(CanMaster *m, uint8_t cmd, uint8_t node_id);
/** @brief 广播 STOP 语义: 先失效所有节点本地运动/待执行命令, 再排 NMT STOP */
int CanMaster_BroadcastStop(CanMaster *m);

/** @brief 仅取消某节点本地运动意图/排队/在途 RPDO, 不排新的停机帧 */
void CanMaster_CancelNodeMotion(CanMaster *m, uint8_t node_id);

/**
 * @brief 位置参考失效的唯一后端入口: position_epoch 递增并清 unwrap 参考.
 *        显式 mode ACK / 自动模式切换 / BOOTUP 均必须经此入口.
 */
void CanMaster_InvalidatePositionRef(CanNode *n);

/* 组内部调用: group_ctx=1 时绕过组占用检查; 公开 API 传 0 */
int CanMaster_EnableEx(CanMaster *m, uint8_t node_id, uint8_t group_ctx);
int CanMaster_StopEx(CanMaster *m, uint8_t node_id, uint8_t group_ctx);
int CanMaster_StageTargetEx(CanMaster *m, uint8_t node_id, int32_t target_mdeg,
                            uint16_t seq, uint8_t group_ctx);

/* 组占用权仲裁 (CanGroup 调用) */
int CanMaster_GroupAcquire(CanMaster *m, const uint8_t *node_ids, uint8_t count);
void CanMaster_GroupRelease(CanMaster *m);
uint8_t CanMaster_IsGroupOwned(const CanMaster *m, uint8_t node_id);
uint8_t CanMaster_IsGroupActive(const CanMaster *m);

/* v1.4 组同步原语 */
uint8_t CanMaster_IsV14(const CanMaster *m, uint8_t node_id);

/**
 * @brief 主站会话在线语义: NMT OP + 反馈新鲜 + 最近确有控制帧提交.
 *        仅用于把 0x4002 控制参考超时与真实运动故障区分开, 不代表节点健康.
 */
uint8_t CanMaster_SessionOnline(const CanNode *n, uint32_t now_ms);
/** @brief 预装载目标 (RPDO1 SET_ANGLE + FLAG_STAGE_SYNC), 不立即执行 */
int CanMaster_StageTarget(CanMaster *m, uint8_t node_id, int32_t target_mdeg, uint16_t seq);
/** @brief 广播 SYNC 0x080: {group, seq, action} */
int CanMaster_SendSync(CanMaster *m, uint8_t group, uint16_t seq, uint8_t action);
/* 清除指定组事务尚未发送的 COMMIT; 不取消硬件邮箱中的帧。 */
void CanMaster_CancelCommit(CanMaster *m, uint8_t group, uint16_t seq);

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
