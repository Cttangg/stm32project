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
#define MT6701_REG_CTRL       0x01    /* 控制寄存器 */
#define MT6701_REG_STATUS     0x02    /* 状态寄存器 */
#define MT6701_REG_ANGLE_MSB  0x03    /* 角度高字节 (13:6) */
#define MT6701_REG_ANGLE_LSB  0x04    /* 角度低字节 (5:0) */
#define MT6701_REG_ZERO_MSB   0x05    /* 零位补偿高字节 */
#define MT6701_REG_ZERO_LSB   0x06    /* 零位补偿低字节 */
#define MT6701_REG_WHOAMI     0x0F    /* 芯片 ID (部分版本返回 0x00, 勿用作校验) */

/* ========================================================================= */
/*  分辨率常量                                                                */
/* ========================================================================= */
#define MT6701_CPR            16384.0f   /* 每圈计数值 (2^14) */
#define MT6701_LSB_DEG        0.02197265625f /* 每 LSB 角度 */

/* ========================================================================= */
/*  控制寄存器位定义                                                           */
/* ========================================================================= */
#define MT6701_CTRL_FILTER_MASK  0x0C   /* 滤波级别 [3:2] */
#define MT6701_CTRL_FILTER_LOW   0x00   /* 低滤波, 响应 0.5ms */
#define MT6701_CTRL_FILTER_MED   0x04   /* 中滤波, 响应 2ms */
#define MT6701_CTRL_FILTER_HIGH  0x08   /* 高滤波, 响应 8ms */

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
 * @brief  读取累积圈数和圈内角度 (多圈跟踪)
 * @param  turns  输出: 累计整圈数 (带符号)
 * @return 圈内角度 (0~360°)
 * @note   I2C 读失败时不更新圈数 (无效读数保护)
 */
float MT6701_ReadMultiTurn(int32_t *turns);

/** @brief 当前累计圈数 (带符号, 多圈跟踪状态) */
int32_t MT6701_GetTurns(void);

/** @brief 把当前圈数清零 (以当前点重新作为 0 圈参考) */
void MT6701_ResetTurns(void);

/**
 * @brief  检查磁铁是否正常
 * @retval 1 = 正常, 0 = 太远/太近/缺失
 */
uint8_t MT6701_IsMagnetOK(void);

/**
 * @brief  检查数据是否更新 (自上次读取后)
 * @retval 1 = 有新数据, 0 = 无更新
 */
uint8_t MT6701_IsDataUpdated(void);

/**
 * @brief  设置零位 (将当前角度作为 0°)
 * @retval 0 = 成功
 */
int MT6701_SetZeroPosition(void);

/**
 * @brief  设置滤波级别
 * @param  level: MT6701_CTRL_FILTER_LOW / MED / HIGH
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