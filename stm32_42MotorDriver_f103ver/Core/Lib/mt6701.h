/**
 ******************************************************************************
 * @file    mt6701.h
 * @brief   MT6701 磁编码器 I²C 驱动 — 公开 API
 *
 * 传感器: MagnTek MT6701 14-bit 霍尔磁编码器
 * 接口:   I²C 硬件外设 I2C1 (PB6=SCL, PB7=SDA, 400kHz)
 * 分辨率: 14-bit (16384 点/圈, ≈0.022°/LSB)
 * 地址:   0x06 (7-bit)
 * 引脚:   PB6=SCL, PB7=SDA
 ******************************************************************************
 */
#ifndef __MT6701_H
#define __MT6701_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ========================================================================= */
/*  I²C 地址                                                                  */
/* ========================================================================= */
#define MT6701_I2C_ADDR       0x06    /* 7-bit 地址 */

/* ========================================================================= */
/*  寄存器映射                                                                */
/* ========================================================================= */
/*
 * 仅保留有官方手册依据、且本驱动实际使用的角度寄存器。
 * 注意: 旧版本曾使用 0x01/0x02/0x05/0x06/0x0F 作为 CTRL/STATUS/ZERO/WHOAMI,
 * 但 MT6701 官方 I2C 手册中零位/迟滞位于 0x32/0x33/0x34, 且并非上述布局。
 * 本驱动不再猜测这些寄存器; 相关 API 明确返回“不支持”(见下).
 * 角度双字节连续读取能力仍需按具体芯片版本/时序做硬件核实.
 */
#define MT6701_REG_ANGLE_MSB  0x03    /* 角度高字节 (13:6) */
#define MT6701_REG_ANGLE_LSB  0x04    /* 角度低字节 (5:0) */

/* ========================================================================= */
/*  分辨率常量                                                                */
/* ========================================================================= */
#define MT6701_CPR            16384.0f   /* 每圈计数值 (2^14) */
#define MT6701_LSB_DEG        0.02197265625f /* 每 LSB 角度 */

/* ========================================================================= */
/*  样本 (反馈有效性 / 时间戳 / 多圈可信度)                                    */
/* ========================================================================= */
/** 两次有效样本间隔超过该值时, 期间可能已丢失整圈, 多圈坐标不可信 */
#define MT6701_TURN_GAP_MS    100u

typedef struct {
    uint8_t  valid;          /* 1=本次 I2C 读取成功且角度可用 */
    uint8_t  initialized;    /* 1=器件曾初始化成功 */
    uint8_t  turns_trusted;  /* 1=本次多圈计数基于相邻有效样本, 可作连续角 */
    uint32_t tick_ms;        /* 本次采样时刻 (HAL_GetTick) */
    uint16_t raw;            /* 14-bit 原始角 (valid=0 时为上次有效值或 0) */
    float    angle_deg;      /* 圈内角 0~360 (valid=0 时保留上次有效值) */
    int32_t  turns;          /* 累计整圈 (有效样本才更新) */
    float    continuous_deg; /* turns*360 + angle_deg */
} MT6701_Sample;

/* ========================================================================= */
/*  API                                                                       */
/* ========================================================================= */

/**
 * @brief  初始化 MT6701
 * @retval  0 = 成功 (地址 0x06 应答)
 * @retval -1 = 无器件 (未接线/未上电)
 */
int MT6701_Init(void);

/**
 * @brief  读取原始 14-bit 角度值
 * @return 0~16383
 */
uint16_t MT6701_ReadRaw(void);

/**
 * @brief  读取角度 (度)
 * @return 0.0f ~ 360.0f
 */
float MT6701_ReadDegrees(void);

/**
 * @brief  读取角度 (弧度)
 * @return 0.0f ~ 2π
 */
float MT6701_ReadRadians(void);

/**
 * @brief  读取一个带有效性的反馈样本 (推荐给闭环使用)
 * @param  out 输出样本; 读失败/未初始化时 valid=0, 且不更新多圈状态
 * @retval 1=valid, 0=无效
 * @note   turns_trusted=0 表示多圈坐标不可信 (长间隔后锁存, 直到显式
 *         MT6701_ReestablishTurns() / MT6701_ResetTurns() 重建参考).
 *         连续角此时不得用于跨圈闭环; 调用方应停机并等待显式重建/新目标.
 */
uint8_t MT6701_ReadSample(MT6701_Sample *out);

/**
 * @brief  读取累积圈数和圈内角度 (兼容旧 API)
 * @param  turns  输出: 累计整圈数 (带符号)
 * @return 圈内角度 (0~360°); 无效样本返回 0
 * @note   闭环请改用 MT6701_ReadSample(), 以区分“真实 0°”与读失败.
 */
float MT6701_ReadMultiTurn(int32_t *turns);

/** @brief 当前累计圈数 (带符号, 多圈跟踪状态) */
int32_t MT6701_GetTurns(void);

/** @brief 最后一次有效样本的连续角 (turns*360 + 圈内角) */
float MT6701_GetContinuousDegrees(void);

/** @brief 复制最后一次样本 (不触发 I2C) */
uint8_t MT6701_GetLastSample(MT6701_Sample *out);

/**
 * @brief 显式重建多圈坐标 (清除“坐标失效”锁存)
 * @param turns 以当前圈内角为基准的累计圈数 (通常为 0)
 * @retval 0=成功 (下一有效样本重新建立参考)
 * @note  只有本函数/ResetTurns 能解除长间隔造成的 turns_trusted=0 锁存;
 *        正常样本不会自动恢复可信. 重建后闭环仍需上层显式下发新目标.
 */
int  MT6701_ReestablishTurns(int32_t turns);

/** @brief 把当前圈数清零并清除坐标失效锁存 (等价 ReestablishTurns(0)) */
void MT6701_ResetTurns(void);

/**
 * @brief  磁铁状态 (当前版本不支持)
 * @retval 恒为 0
 * @note   旧实现读取无手册依据的 0x02, 已停用; 调用方不应依赖本接口.
 */
uint8_t MT6701_IsMagnetOK(void);

/**
 * @brief  数据更新标志 (当前版本不支持)
 * @retval 恒为 0
 * @note   旧实现读取无手册依据的 0x02, 已停用.
 */
uint8_t MT6701_IsDataUpdated(void);

/**
 * @brief  设置零位 (当前版本不支持)
 * @retval -3 = 不支持 (未获得官方 0x32/0x33 写入时序/位域核实, 不盲写)
 */
int MT6701_SetZeroPosition(void);

/**
 * @brief  设置滤波 (当前版本不支持, 空操作)
 * @note   0x01/CTRL 无官方手册依据, 已停用; 滤波请在 CubeMX/外部配置.
 */
void MT6701_SetFilter(uint8_t level);

/* ========================================================================= */
/*  健康监测 (供 CAN 故障上报 / I2C 总线自恢复使用)                           */
/* ========================================================================= */

/** @brief 连续读失败达到该阈值即视为异常 (偶发错误忽略) */
#define MT6701_ERR_THRESHOLD   3

/**
 * @brief  健康检查 + 自动 I2C 总线恢复 (9 脉冲 + STOP)
 * @retval 0 = 正常
 * @retval 1 = I2C 总线锁死 (已尝试恢复, 之后恢复正常)
 * @retval 2 = 编码器无应答 (未接线/未上电)
 */
uint8_t MT6701_CheckHealth(void);

/** @brief 1=正常 0=异常 (连续失败 >= 阈值) */
uint8_t MT6701_IsHealthy(void);

/** @brief 累计读失败次数 */
uint32_t MT6701_GetErrorCount(void);

/** @brief 连续失败次数 (0=正常) */
uint32_t MT6701_GetConsecutiveErrors(void);

#ifdef __cplusplus
}
#endif

#endif /* __MT6701_H */