/**
 ******************************************************************************
 * @file    motor_can.h
 * @brief   42 电机 CAN 从机协议层 (工业风格, 参考 CANopen CiA301)
 *
 * 标识符: 11-bit 标准帧, ID = (功能码 << 7) | 节点号
 *   功能码    COB-ID        方向       报文
 *   0x0       0x000         主→广播     NMT  网络管理
 *   0x1       0x080         主→广播     SYNC 同步
 *   0x1       0x080+ID      从→主       EMCY 故障上报
 *   0x3       0x180+ID      从→主       TPDO1 实时反馈
 *   0x4       0x200+ID      主→从       RPDO1 实时控制
 *   0x5       0x280+ID      从→主       TPDO2 诊断
 *   0x6       0x300+ID      主→从       RPDO2 位置+前馈
 *   0xB       0x580+ID      从→主       SDO 响应
 *   0xC       0x600+ID      主→从       SDO 请求
 *   0xE       0x700+ID      从→主       心跳
 *
 * 字节序: 小端。角度单位 0.001°；MOVE/SPEED 运行协议见 docs/CAN_v1.5_Runtime.md。
 * 详见 docs/CAN_Protocol.md
 ******************************************************************************
 */
#ifndef __MOTOR_CAN_H
#define __MOTOR_CAN_H

#include <stdint.h>
#include "tmc2209.h"
#include "motor_pid.h"
#include "motor_profile.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/*  节点 ID (编译期默认; 运行时可经 SDO 0x2000 修改, 复位失效)                 */
/* ========================================================================= */
#ifndef MOTOR_CAN_NODE_ID
#define MOTOR_CAN_NODE_ID   5
#endif

/* ========================================================================= */
/*  位置模式 (OD 0x2105; 运行时可经 SDO 修改, RAM, 复位失效)                   */
/* ========================================================================= */
#define MCAN_POSMODE_WRAP   0u   /* 单圈卷绕 (默认, 兼容 v1.1) */
#define MCAN_POSMODE_CONT   1u   /* 连续多圈 */

#ifndef MOTOR_CAN_POS_MODE
#define MOTOR_CAN_POS_MODE  MCAN_POSMODE_WRAP
#endif

/* ========================================================================= */
/*  COB-ID 构造                                                               */
/* ========================================================================= */
#define MCAN_COB(func, node)   ((((uint32_t)(func)) << 7) | ((uint32_t)(node) & 0x7Fu))

#define MCAN_FUNC_NMT     0x0u
#define MCAN_FUNC_EMCY    0x1u
#define MCAN_FUNC_SYNC    0x1u
#define MCAN_FUNC_TPDO1   0x3u
#define MCAN_FUNC_RPDO1   0x4u
#define MCAN_FUNC_TPDO2   0x5u
#define MCAN_FUNC_RPDO2   0x6u
#define MCAN_FUNC_TSDO    0xBu
#define MCAN_FUNC_RSDO    0xCu
#define MCAN_FUNC_HB      0xEu

/* v1.4: 同步应答 SYNC_ACK = 0x380 + ID (功能码 7) */
#define MCAN_FUNC_SYNCACK 0x07u

#define MCAN_COB_NMT     0x000u
#define MCAN_COB_SYNC    0x080u

/* ========================================================================= */
/*  NMT                                                                       */
/* ========================================================================= */
#define MCAN_NMT_START       0x01u
#define MCAN_NMT_STOP        0x02u
#define MCAN_NMT_PREOP       0x80u
#define MCAN_NMT_RESET_NODE  0x81u
#define MCAN_NMT_RESET_COMM  0x82u
#define MCAN_NMT_INIT        0x83u   /* 自定义会话初始化，DLC=8，详见协议文档 */
#define MCAN_INIT_TIMEOUT_MS 2000u
#define MCAN_INIT_STABLE_MS  100u

/* 节点状态 (心跳字节值, 与 CANopen 对齐) */
#define MCAN_STATE_BOOTUP       0x00u
#define MCAN_STATE_STOPPED      0x04u
#define MCAN_STATE_OPERATIONAL  0x05u
#define MCAN_STATE_PREOP        0x7Fu

/* ========================================================================= */
/*  RPDO1 控制字                                                              */
/* ========================================================================= */
#define MCAN_CMD_NOP        0x00u
#define MCAN_CMD_SET_ANGLE  0x01u   /* int32 = 0.001° (0~359999 / 连续可多圈) */
#define MCAN_CMD_SET_VEL    0x02u   /* int32 = 0.001 °/s (带符号, 开环)      */
#define MCAN_CMD_ENABLE     0x03u   /* 使能 + 锁定当前角          */
#define MCAN_CMD_DISABLE    0x04u   /* 停止 + 失能                */
#define MCAN_CMD_MOVE       0x05u   /* v1.5: 自动使能并运行到位, SEQ 幂等 */
#define MCAN_CMD_SPEED      0x06u   /* v1.5: 同一 SEQ 中途更新最大速度, 0.001 °/s */

#define MCAN_FLAG_FORCE_EN  0x01u   /* RPDO1 Byte7 bit0; 保留字段, 不再绕过启动门禁 */
#define MCAN_FLAG_STAGE_SYNC 0x02u  /* RPDO1 Byte7 bit1: 只预装载, 等 SYNC/COMMIT */

/* RPDO2 控制字: 位置 + 速度前馈 (ff 单位 0.1 °/s) */
#define MCAN_RPDO2_POS_FF   0x01u
#define MCAN_RPDO2_FF_SCALE 0.1f

/* ========================================================================= */
/*  v1.4 组同步                                                               */
/* ========================================================================= */
/* SYNC (0x080) DLC>=4 时的 action */
#define MCAN_SYNC_FEED           0x00u   /* v1.5: group=0 广播保活, 不启动/恢复运动 */
#define MCAN_SYNC_COMMIT         0x01u   /* 提交 group_id+seq 对应的预装载目标 */
#define MCAN_SYNC_ABORT_PENDING  0x02u   /* 取消指定序号的待执行目标 */
#define MCAN_SYNC_GROUP_STOP     0x03u   /* 组级停止 */

/* SYNC_ACK status */
#define MCAN_ACK_REJECTED   0u
#define MCAN_ACK_READY      1u   /* 已缓存待执行目标 */
#define MCAN_ACK_COMMITTED  2u
#define MCAN_ACK_RUNNING    3u
#define MCAN_ACK_STOPPED    4u
#define MCAN_ACK_FAULT      5u
#define MCAN_ACK_DONE       6u   /* v1.5: 当前 SEQ 已到位 */
#define MCAN_ACK_INIT_READY 7u   /* DLC=8，尾部回显u32会话号 */
#define MCAN_ACK_INIT_REJECTED 8u
#define MCAN_ACK_INIT_BUSY  9u

/* 同步能力位 (OD 0x2111) */
#define MCAN_SYNCCAP_GROUP_PTP      0x01u
#define MCAN_SYNCCAP_GROUP_TRACKING 0x02u
#define MCAN_SYNCCAP_SESSION_INIT   0x04u

/* 命令模式 (OD 0x210C) */
#define MCAN_CMDMODE_PTP      0u   /* 点到点: 目标锁存, 不做控制帧超时 */
#define MCAN_CMDMODE_TRACKING 1u   /* 周期跟踪: 需周期 RPDO/SYNC */

/* ========================================================================= */
/*  TPDO1 状态字                                                              */
/* ========================================================================= */
#define MCAN_ST_ENABLED      (1u << 0)
#define MCAN_ST_PID_ACTIVE   (1u << 1)
#define MCAN_ST_INPOS        (1u << 2)
#define MCAN_ST_FAULT        (1u << 3)
#define MCAN_ST_ENC_OK       (1u << 4)
#define MCAN_ST_CAN_ONLINE   (1u << 5)
#define MCAN_ST_TARGET_SET   (1u << 6)
#define MCAN_ST_BUSOFF       (1u << 7)
/* bit 8..11 = PID 状态机 (0=DISABLED 1=MOVING 2=APPROACHING 3=SETTLING 4=HOLDING) */
#define MCAN_ST_SYNC_ARMED   (1u << 12)  /* v1.4: 已预装载, 等待 COMMIT */
#define MCAN_ST_GROUP_FAULT  (1u << 13)  /* v1.4: 组停止/组故障锁存 */

/* ========================================================================= */
/*  SDO 命令字                                                                */
/* ========================================================================= */
#define MCAN_SDO_READ        0x40u
#define MCAN_SDO_WRITE_1     0x2Fu
#define MCAN_SDO_WRITE_2     0x2Bu
#define MCAN_SDO_WRITE_3     0x27u
#define MCAN_SDO_WRITE_4     0x23u
#define MCAN_SDO_READ_RESP_1 0x4Fu
#define MCAN_SDO_READ_RESP_2 0x4Bu
#define MCAN_SDO_READ_RESP_4 0x43u
#define MCAN_SDO_WRITE_ACK   0x60u
#define MCAN_SDO_ABORT       0x80u

/* ========================================================================= */
/*  对象字典索引                                                              */
/* ========================================================================= */
#define MCAN_OD_DEVICE_TYPE   0x1000u
#define MCAN_OD_IDENTITY      0x1018u
#define MCAN_OD_NODE_ID       0x2000u
#define MCAN_OD_MICROSTEP     0x2001u
#define MCAN_OD_PID_KP        0x2002u
#define MCAN_OD_PID_KI        0x2003u
#define MCAN_OD_PID_KD        0x2004u
#define MCAN_OD_MAX_SPEED     0x2005u
#define MCAN_OD_MAX_ACCEL     0x2006u
#define MCAN_OD_DEADBAND_IN   0x2007u
#define MCAN_OD_DEADBAND_OUT  0x2008u
#define MCAN_OD_D_ALPHA       0x2009u
#define MCAN_OD_STICTION      0x200Au
#define MCAN_OD_SETTLE_TIME   0x200Bu   /* f32 RW s */
#define MCAN_OD_VEL_MEAS_CLAMP 0x200Cu  /* f32 RW deg/s */
#define MCAN_OD_COMP_MAX_ERR  0x200Du   /* f32 RW deg */
#define MCAN_OD_HOLD_VEL_THRESH 0x200Eu /* f32 RW deg/s */
#define MCAN_OD_TARGET_ANGLE  0x2100u
#define MCAN_OD_CURRENT_ANGLE 0x2101u
#define MCAN_OD_CURRENT_VEL   0x2102u
#define MCAN_OD_PID_ERROR     0x2103u
#define MCAN_OD_STEP_COUNT    0x2104u
#define MCAN_OD_POS_MODE      0x2105u   /* u8  RW 0=单圈 1=连续 */
#define MCAN_OD_CONT_ANGLE    0x2106u   /* i32 RO 连续角 0.001° (mode=1) */
#define MCAN_OD_PROFILE       0x2107u   /* u8  RW 0=云台 1=龙门 (停机切换) */
#define MCAN_OD_SOFT_MIN      0x2108u   /* i32 RW 软下限 0.001° */
#define MCAN_OD_SOFT_MAX      0x2109u   /* i32 RW 软上限 0.001° */
#define MCAN_OD_SOFT_EN       0x210Au   /* u8  RW 软限位使能 */
#define MCAN_OD_MULTITURN_RESET 0x210Bu /* u8  W  写1: 显式重建多圈零点/清除坐标失效 */
#define MCAN_OD_CMD_MODE      0x210Cu   /* u8  RW 0=PTP 1=TRACKING */
#define MCAN_OD_GROUP_ID      0x2110u   /* u8  RW 组 ID (0=未分组) */
#define MCAN_OD_SYNC_CAP      0x2111u   /* u8  RO 同步能力位 */
#define MCAN_OD_INIT_SESSION  0x2114u   /* u32 RO 最后成功INIT会话号，0=尚未初始化 */
#define MCAN_OD_GROUP_SYNC_TO 0x2112u   /* u16 RW 预装载超时 ms */
#define MCAN_OD_GROUP_REF_TO  0x2113u   /* u16 RW 组跟踪参考超时 ms (0=用0x2303) */
#define MCAN_OD_STATUS_WORD   0x2200u
#define MCAN_OD_FAULT_CODE    0x2201u
#define MCAN_OD_FAULT_REG     0x2202u
#define MCAN_OD_HB_PERIOD     0x2300u
#define MCAN_OD_DIAG          0x2203u   /* u32 RO, sub: 见 motor_can.c */
#define MCAN_OD_TPDO1_PERIOD  0x2301u
#define MCAN_OD_TPDO2_PERIOD  0x2302u
#define MCAN_OD_RX_WATCHDOG   0x2303u   /* u16 控制帧新鲜度超时 (ms, 0=关) */
#define MCAN_OD_TPDO1_MODE    0x2304u
#define MCAN_OD_OUTPUT        0x2400u   /* sub1=OUT0, sub2=OUT1; u8 RW */
#define MCAN_OD_LINK_TIMEOUT  0x2305u   /* u16 任意主机帧超时 (ms, 0=关) */

/* ========================================================================= */
/*  故障码 / 故障寄存器位                                                     */
/* ========================================================================= */
#define MCAN_FAULT_NONE        0x0000u
#define MCAN_FAULT_GENERIC     0x1000u
#define MCAN_FAULT_I2C_LOCK    0x2000u   /* I2C 总线锁死 */
#define MCAN_FAULT_ENC_MISSING 0x2001u   /* 编码器无应答 */
#define MCAN_FAULT_ENC_DATA    0x2002u   /* 编码器数据/磁铁异常 */
#define MCAN_FAULT_POS_ERR     0x3000u   /* 位置误差过大 (失步堵转) */
#define MCAN_FAULT_CAN_BUSOFF  0x4000u   /* CAN 总线离线 */
#define MCAN_FAULT_CAN_ERR     0x4001u   /* CAN 错误计数超限 */
#define MCAN_FAULT_CAN_TIMEOUT 0x4002u   /* CAN 通信看门狗超时 */
#define MCAN_FAULT_PARAM       0x5000u   /* 参数越界 */

#define MCAN_FR_I2C        (1u << 0)
#define MCAN_FR_ENC_MISS   (1u << 1)
#define MCAN_FR_ENC_DATA   (1u << 2)
#define MCAN_FR_POS_ERR    (1u << 3)
#define MCAN_FR_CAN        (1u << 4)
#define MCAN_FR_PARAM      (1u << 5)

/* SDO 中止码 */
#define MCAN_ABORT_NOT_EXIST     0x06020000u
#define MCAN_ABORT_SUB_NOT_EXIST 0x06090011u
#define MCAN_ABORT_READ_ONLY     0x06010002u
#define MCAN_ABORT_RANGE         0x06090030u
#define MCAN_ABORT_TYPE          0x06070010u
#define MCAN_ABORT_STATE         0x08000022u   /* 当前状态/反馈不允许该操作 */

/* ========================================================================= */
/*  信息                                                                      */
/* ========================================================================= */
typedef struct {
    uint8_t  node_id;
    uint8_t  state;          /* NMT 状态 */
    uint8_t  online;         /* 控制链路在线 */
    uint16_t fault_code;
    uint16_t fault_reg;
    uint32_t rx_cmd_count;   /* 收到的控制帧计数 */
    uint32_t tx_count;       /* 发出的协议帧计数 */
} MotorCAN_Info;

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */

/** @brief 初始化协议层 (在 CAN_Init 之后调用) */
void MotorCAN_Init(TMC2209_HandleTypeDef *motor, MotorPID *pid, uint8_t node_id);

/** @brief 主循环周期调用: 处理接收帧 + 定时上报 + 看门狗 */
void MotorCAN_Task(void);

/** @brief 读节点号 */
uint8_t MotorCAN_GetNodeId(void);

/** @brief 读 NMT 状态 */
uint8_t MotorCAN_GetState(void);

/** @brief 运行时修改节点号 (同时重配硬件过滤, 复位失效) */
void MotorCAN_SetNodeId(uint8_t node_id);

/** @brief 置位故障 (code + 寄存器位), 变化时自动发 EMCY */
void MotorCAN_RaiseFault(uint16_t code, uint16_t reg_bit);

/** @brief 清除故障位; 全部清除后故障码归零 */
void MotorCAN_ClearFault(uint16_t reg_bit);

/** @brief 读信息 (含故障码/状态) */
const MotorCAN_Info *MotorCAN_GetInfo(void);

/** @brief 主动发一帧 EMCY (故障变化时内部自动调用) */
void MotorCAN_SendEmcy(void);

/** @brief 立即发一帧 TPDO1 (自检/调试用, 验证发送通路) */
void MotorCAN_SendTpdo1Now(void);
void MotorCAN_DiagEncoder(uint8_t ok);

/**
 * @brief 切换应用 profile (0=云台 1=龙门): 先停机, 再设细分/换算/PID 参数
 * @note  RAM 生效, 复位恢复 MOTOR_APP_PROFILE
 */
void MotorCAN_SetProfile(uint8_t profile);

/** @brief 当前 profile */
uint8_t MotorCAN_GetProfile(void);

/** @brief 组 ID (0=未分组) */
uint8_t MotorCAN_GetGroupId(void);

/** @brief 设置组 ID (0=未分组; RAM) */
void MotorCAN_SetGroupId(uint8_t group_id);

/** @brief 组状态: bit0=已预装载(ARMED), bit1=组故障锁存 */
uint8_t MotorCAN_GetGroupStatus(void);

#ifdef MOTOR_CAN_TEST
/** @brief 仅 host 测试: 预置组序号基线, 用于验证 16bit 回绕 */
void MotorCAN_TestSetCommitSeq(uint16_t seq, uint8_t have_commit);
#endif

/**
 * @brief 开环运动门禁: OPERATIONAL 且无组/本地故障锁存
 * @note  不要求编码器健康; 用于 SET_VEL / 手动 step.
 */
uint8_t MotorCAN_IsMotionAllowed(void);

/**
 * @brief 闭环运动门禁: 开环门禁 + 驱动已使能 + 新鲜有效样本 + 坐标可信
 * @note  SDO 目标/位置 RPDO/组 COMMIT 必须通过此门禁.
 */
uint8_t MotorCAN_IsClosedLoopAllowed(void);

/**
 * @brief 取当前可用于闭环锁定的反馈角 (按 WRAP/CONT 表示)
 * @retval 1=成功; 0=无新鲜有效样本/坐标失效
 * @note  禁止用旧的 MotorPID.current 直接锁定位置.
 */
uint8_t MotorCAN_GetControlFeedback(float *angle_deg);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_CAN_H */
