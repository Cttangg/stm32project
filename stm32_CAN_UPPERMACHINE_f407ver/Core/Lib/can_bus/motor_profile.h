/**
 ******************************************************************************
 * @file    motor_profile.h
 * @brief   42 电机设备语义层 (RPDO 命令 / TPDO 状态 / 故障 / OD / 单位换算)
 *
 * 只放"电机协议语义", 不含总线管理逻辑. 换设备类型时替换本层即可.
 * 协议: stm32_42MotorDriver_f103ver/docs/CAN_Protocol.md v1.3
 *       (v1.3: 速度/加速度统一为物理单位 °/s、°/s²)
 ******************************************************************************
 */
#ifndef __MOTOR_PROFILE_H
#define __MOTOR_PROFILE_H

#include <stdint.h>
#include "can_bus.h"

#define MOTOR_MAX_COMMAND_DPS 1440.0f

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/*  RPDO1 控制字 / FLAG                                                       */
/* ========================================================================= */
/* 主站对从机profile0只读校验的参数期望；当前节点5使用profile0。 */
#define MOTOR_PROFILE0_HOLD_ENTER_DEG 0.30f
#define MOTOR_PROFILE0_HOLD_EXIT_DEG  0.38f
#define MOTOR_PROFILE0_PID_KP 16.0f
#define MOTOR_PROFILE0_PID_KI 0.0f
#define MOTOR_PROFILE0_PID_KD 0.25f

#define MOTOR_CMD_NOP        0x00u
#define MOTOR_CMD_SET_ANGLE  0x01u   /* int32 mdeg */
#define MOTOR_CMD_SET_VEL    0x02u   /* int32 0.001 °/s (开环, 带符号) */
#define MOTOR_CMD_ENABLE     0x03u
#define MOTOR_CMD_DISABLE    0x04u
#define MOTOR_CMD_MOVE       0x05u   /* v1.5: 自动使能、运行到位、SEQ 幂等 */
#define MOTOR_CMD_SPEED      0x06u   /* v1.5: 当前执行序号的最大速度, 0.001 °/s */
#define MOTOR_FLAG_FORCE_EN  0x01u
#define MOTOR_FLAG_STAGE_SYNC 0x02u   /* v1.4: 只预装载, 等 SYNC COMMIT 执行 */

/* v1.4 SYNC action / SYNC_ACK status */
#define MOTOR_SYNC_COMMIT      0x01u
#define MOTOR_SYNC_FEED        0x00u   /* v1.5: group=0, 整条总线一次保活 */
#define MOTOR_SYNC_ABORT       0x02u
#define MOTOR_SYNC_GROUP_STOP  0x03u

#define MOTOR_SYNC_ACK_REJECTED  0u
#define MOTOR_SYNC_ACK_READY     1u
#define MOTOR_SYNC_ACK_COMMITTED 2u
#define MOTOR_SYNC_ACK_RUNNING   3u
#define MOTOR_SYNC_ACK_STOPPED   4u
#define MOTOR_SYNC_ACK_FAULT     5u
#define MOTOR_SYNC_ACK_DONE      6u
#define MOTOR_SYNC_ACK_INIT_READY    7u
#define MOTOR_SYNC_ACK_INIT_REJECTED 8u
#define MOTOR_SYNC_ACK_INIT_BUSY     9u
#define MOTOR_SYNC_CAP_SESSION_INIT  0x04u
#define MOTOR_NMT_INIT               0x83u

/* RPDO2 控制字 */
#define MOTOR_RPDO2_POS_FF   0x01u

/* ========================================================================= */
/*  TPDO1 状态字位                                                            */
/* ========================================================================= */
#define MOTOR_ST_ENABLED     (1u << 0)
#define MOTOR_ST_PID_ACTIVE  (1u << 1)
#define MOTOR_ST_INPOS       (1u << 2)
#define MOTOR_ST_FAULT       (1u << 3)
#define MOTOR_ST_ENC_OK      (1u << 4)
#define MOTOR_ST_CAN_ONLINE  (1u << 5)
#define MOTOR_ST_TARGET_SET  (1u << 6)
#define MOTOR_ST_BUSOFF      (1u << 7)
#define MOTOR_ST_SYNC_ARMED  (1u << 12)  /* v1.4: 有预装载, 等 COMMIT */
#define MOTOR_ST_GROUP_FAULT (1u << 13)  /* v1.4: 组停止/故障锁存 */
/* bit 8..11 = PID 状态机 */
#define MOTOR_ST_STATE_SHIFT 8u
#define MOTOR_ST_STATE_MASK  0x0Fu

/* ========================================================================= */
/*  对象字典索引 (SDO)                                                        */
/* ========================================================================= */
#define MOTOR_OD_DEVICE_TYPE    0x1000u
#define MOTOR_OD_IDENTITY       0x1018u
#define MOTOR_OD_VERSION_SUB    3u       /* 0x1018.3 版本 */
#define MOTOR_OD_NODE_ID        0x2000u
#define MOTOR_OD_MICROSTEP      0x2001u
#define MOTOR_OD_PID_KP         0x2002u
#define MOTOR_OD_PID_KI         0x2003u
#define MOTOR_OD_PID_KD         0x2004u
#define MOTOR_OD_MAX_SPEED      0x2005u
#define MOTOR_OD_MAX_ACCEL      0x2006u
#define MOTOR_OD_DEADBAND_IN    0x2007u
#define MOTOR_OD_DEADBAND_OUT   0x2008u
#define MOTOR_OD_D_ALPHA        0x2009u
#define MOTOR_OD_STICTION       0x200Au
#define MOTOR_OD_SETTLE_TIME    0x200Bu   /* f32 s (v1.3) */
#define MOTOR_OD_VEL_MEAS_CLAMP 0x200Cu   /* f32 °/s (v1.3) */
#define MOTOR_OD_COMP_MAX_ERR   0x200Du   /* f32 ° (v1.3) */
#define MOTOR_OD_HOLD_VEL_THRESH 0x200Eu  /* f32 °/s (v1.3) */
#define MOTOR_OD_TARGET_ANGLE   0x2100u
#define MOTOR_OD_CURRENT_ANGLE  0x2101u
#define MOTOR_OD_CURRENT_VEL    0x2102u
#define MOTOR_OD_PID_ERROR      0x2103u
#define MOTOR_OD_STEP_COUNT     0x2104u
#define MOTOR_OD_POS_MODE       0x2105u   /* u8  RW 0=单圈 1=连续 */
#define MOTOR_OD_CONT_ANGLE     0x2106u   /* i32 RO 连续角 mdeg */
#define MOTOR_OD_PROFILE        0x2107u   /* u8  RW 0=云台 1=龙门 (v1.3) */
#define MOTOR_OD_SOFT_MIN       0x2108u   /* i32 RW 软下限 0.001° (v1.3) */
#define MOTOR_OD_SOFT_MAX       0x2109u   /* i32 RW 软上限 0.001° (v1.3) */
#define MOTOR_OD_SOFT_EN        0x210Au   /* u8  RW 软限位使能 (v1.3) */
#define MOTOR_OD_CMD_MODE       0x210Cu   /* u8  RW 0=PTP 1=TRACKING (v1.3) */
#define MOTOR_OD_GROUP_ID       0x2110u   /* u8  RW 组 ID (v1.4) */
#define MOTOR_OD_SYNC_CAP       0x2111u   /* u8 RO 同步能力位 (v1.4) */
#define MOTOR_OD_INIT_SESSION   0x2114u   /* u32 RO 从机最后成功INIT会话 */
#define MOTOR_OD_GROUP_TIMEOUT  0x2112u   /* u16 RW 组参考超时 ms (v1.4) */
#define MOTOR_OD_STATUS_WORD    0x2200u
#define MOTOR_OD_FAULT_CODE     0x2201u
#define MOTOR_OD_FAULT_REG      0x2202u
#define MOTOR_OD_HB_PERIOD      0x2300u
#define MOTOR_OD_TPDO1_PERIOD   0x2301u
#define MOTOR_OD_TPDO2_PERIOD   0x2302u
#define MOTOR_OD_RX_WATCHDOG    0x2303u
#define MOTOR_OD_TPDO1_MODE     0x2304u
#define MOTOR_OD_OUTPUT         0x2400u   /* sub1=OUT0, sub2=OUT1; u8 RW */
#define MOTOR_OD_LINK_TIMEOUT   0x2305u   /* u16 RW 链路超时 ms (v1.3) */

/* 位置模式取值 (OD 0x2105) */
#define MOTOR_POSMODE_WRAP      0u
#define MOTOR_POSMODE_CONT      1u

/* 应用 profile / 命令模式 (v1.3) */
#define MOTOR_PROFILE_GIMBAL    0u
#define MOTOR_PROFILE_GANTRY    1u
#define MOTOR_CMDMODE_PTP       0u
#define MOTOR_CMDMODE_TRACKING  1u

/* 协议版本 (OD 0x1018.3) */
#define MOTOR_PROTO_V13         0x00010003u
#define MOTOR_PROTO_V14         0x00010004u
#define MOTOR_PROTO_V15         0x00010005u

/* ========================================================================= */
/*  故障码 / 故障寄存器位                                                     */
/* ========================================================================= */
#define MOTOR_FAULT_NONE        0x0000u
#define MOTOR_FAULT_I2C_LOCK    0x2000u
#define MOTOR_FAULT_ENC_MISSING 0x2001u
#define MOTOR_FAULT_ENC_DATA    0x2002u
#define MOTOR_FAULT_POS_ERR     0x3000u
#define MOTOR_FAULT_CAN_BUSOFF  0x4000u
#define MOTOR_FAULT_CAN_TIMEOUT 0x4002u
#define MOTOR_FAULT_PARAM       0x5000u

#define MOTOR_FR_I2C       (1u << 0)
#define MOTOR_FR_ENC_MISS  (1u << 1)
#define MOTOR_FR_ENC_DATA  (1u << 2)
#define MOTOR_FR_POS_ERR   (1u << 3)
#define MOTOR_FR_CAN       (1u << 4)
#define MOTOR_FR_PARAM     (1u << 5)

/* ========================================================================= */
/*  单位换算                                                                  */
/* ========================================================================= */
#define MOTOR_MDEG_PER_REV   360000   /* 每圈 0.001° */
#define MOTOR_MDEG_PER_DEG   1000
/* 仅诊断/兼容旧协议用; v1.3 起 max_speed 已是 °/s, 不再用步频换算 */
#define MOTOR_STEPS_PER_REV  6400.0f

/* v1.3 物理单位换算 */
#define MOTOR_RPDO2_FF_SCALE   0.1f   /* RPDO2 前馈: 0.1 °/s / LSB */
#define MOTOR_TPDO2_VEL_SCALE  0.1f   /* TPDO2 vel_cmd/vel_ref: 0.1 °/s / LSB */
#define MOTOR_TPDO1_VEL_SCALE_V13 0.01f  /* v1.3 TPDO1 角速度 */
#define MOTOR_TPDO1_VEL_SCALE_V14 0.1f   /* v1.4 TPDO1 角速度 (量程 ±3276.7°/s) */

/** @brief 单圈角折回 [0, 360000) */
static inline int32_t Motor_WrapMdeg(int32_t m)
{
    m %= MOTOR_MDEG_PER_REV;
    if (m < 0) m += MOTOR_MDEG_PER_REV;
    return m;
}

/** @brief 卷绕差 (target - current) 到 [-180000, 180000] */
static inline int32_t Motor_WrapDiffMdeg(int32_t target, int32_t current)
{
    int32_t d = (target - current) % MOTOR_MDEG_PER_REV;
    if (d >  MOTOR_MDEG_PER_REV / 2) d -= MOTOR_MDEG_PER_REV;
    if (d < -MOTOR_MDEG_PER_REV / 2) d += MOTOR_MDEG_PER_REV;
    return d;
}

/** @brief 角度(deg) → 毫度(mdeg), 四舍五入 */
static inline int32_t Motor_DegToMdeg(float deg)
{
    return (int32_t)((deg >= 0.0f) ? (deg * 1000.0f + 0.5f) : (deg * 1000.0f - 0.5f));
}

/* ========================================================================= */
/*  PDO 编解码                                                                */
/* ========================================================================= */
typedef struct {
    uint16_t status;       /* 状态字 */
    int32_t  pos_mdeg;     /* TPDO1 原始角 (mode0: 0~359999; mode1: 连续) */
    int16_t  vel_01dps;    /* 角速度 0.01°/s */
} MotorTpdo1;

typedef struct {
    uint16_t fault_code;
    int16_t  pid_err_01deg;
    int16_t  vel_cmd_01dps;   /* v1.3: 0.1 °/s */
    int16_t  vel_ref_01dps;   /* v1.3: 0.1 °/s */
} MotorTpdo2;

typedef struct {
    uint16_t fault_code;
    uint8_t  fault_reg_low;
    uint8_t  node_state;
    uint32_t i2c_err_count;
} MotorEmcy;

/* v1.4: SYNC_ACK 0x380+ID / SYNC 0x080 负载 */
typedef struct {
    uint8_t  group;
    uint16_t seq;
    uint8_t  status;
} MotorSyncAck;

void Motor_DecodeTpdo1(const CanFrame *f, MotorTpdo1 *out);
void Motor_DecodeTpdo2(const CanFrame *f, MotorTpdo2 *out);
void Motor_DecodeEmcy(const CanFrame *f, MotorEmcy *out);
void Motor_DecodeSyncAck(const CanFrame *f, MotorSyncAck *out);
void Motor_EncodeSync(uint8_t out[4], uint8_t group, uint16_t seq, uint8_t action);

/** @brief 组 RPDO1 (8B): CMD | param(int32 LE) | SEQ(u16) | FLAG */
void Motor_EncodeRpdo1(uint8_t out[8], uint8_t cmd, int32_t param_mdeg,
                       uint16_t seq, uint8_t flags);

/** @brief 组 RPDO2 (8B): CMD=0x01 | target(int32) | ff(int16, 0.1°/s) | 0 */
void Motor_EncodeRpdo2(uint8_t out[8], int32_t target_mdeg, int16_t ff_01dps,
                       uint16_t seq);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_PROFILE_H */
