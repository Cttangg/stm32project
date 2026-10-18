/**
 ******************************************************************************
 * @file    mt6701.c
 * @brief   MT6701 磁编码器驱动 — 硬件 I²C (HAL_I2C) 实现
 *
 * 读取规则 (MT6701 datasheet):
 *   - 7-bit 从机地址 0x06, 写地址 0x0C / 读地址 0x0D
 *   - 读寄存器: 写寄存器地址(8bit) + Repeated START + 读数据  (= 标准内存读)
 *   - 角度 14-bit: 0x03 = D13..D6, 0x04 = D5..D0(高 6 位)
 *                  raw = (buf[0] << 6) | (buf[1] >> 2)
 *   - WHOAMI (0x0F) = 0x67
 ******************************************************************************
 */
#include "mt6701.h"
#include "main.h"

extern I2C_HandleTypeDef hi2c1;

/* ========================================================================= */
/*  常量                                                                      */
/* ========================================================================= */
#define MT6701_I2C_TIMEOUT  50U   /* ms, 阻塞超时 */

/* ========================================================================= */
/*  内部状态                                                                  */
/* ========================================================================= */
static uint8_t g_inited = 0;

static volatile uint32_t g_err_count  = 0;   /* 累计读失败 */
static volatile uint32_t g_err_consec = 0;   /* 连续读失败 */

/* I²C 总线恢复: 外设 BUSY 卡死时, 9 个 SCL 脉冲 + STOP 解锁 */
static void mt6701_bus_recover(void) {
    GPIO_InitTypeDef g = {0};
    uint8_t i;

    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    for (i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        HAL_Delay(1);
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);
    hi2c1.Instance->CR1 &= ~I2C_CR1_PE;
    hi2c1.Instance->CR1 |=  I2C_CR1_PE;
    g.Mode = GPIO_MODE_AF_OD;
    HAL_GPIO_Init(GPIOB, &g);
}

/* ========================================================================= */
/*  I²C 事务 (HAL 内存读/写 = 寄存器地址 + 数据)                              */
/* ========================================================================= */

/** 读寄存器: 写地址(0x0C)+寄存器 → Repeated START → 读地址(0x0D)+数据 */
static uint8_t mt6701_read_reg(uint8_t reg, uint8_t *buf, uint8_t len) {
    if (HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(MT6701_I2C_ADDR << 1), reg,
                         I2C_MEMADD_SIZE_8BIT, buf, len, MT6701_I2C_TIMEOUT) != HAL_OK) {
        g_err_count++;
        g_err_consec++;
        return 0;
    }
    g_err_consec = 0;
    return 1;
}

/** 写寄存器: 写地址(0x0C)+寄存器+数据 */
static uint8_t mt6701_write_reg(uint8_t reg, uint8_t val) {
    if (HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(MT6701_I2C_ADDR << 1), reg,
                          I2C_MEMADD_SIZE_8BIT, &val, 1, MT6701_I2C_TIMEOUT) != HAL_OK) {
        return 0;
    }
    return 1;
}

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */

int MT6701_Init(void) {
    /* 总线恢复: 设备热插拔可能导致 I2C 外设 BUSY 卡死, 9 脉冲 + STOP 清除 */
    mt6701_bus_recover();

    /* 验证器件存在: 地址 0x06 应答 (实测部分版本 WHOAMI(0x0F) 返回 0x00, 不可用作校验) */
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(MT6701_I2C_ADDR << 1), 3, 10) != HAL_OK)
        return -1;

    g_err_count = 0;
    g_err_consec = 0;
    g_inited = 1;
    return 0;
}

uint16_t MT6701_ReadRaw(void) {
    uint8_t buf[2];
    if (!g_inited) return 0;
    if (!mt6701_read_reg(MT6701_REG_ANGLE_MSB, buf, 2)) return 0;

    /* MT6701 14-bit 寄存器拼合：[0x03]: D13~D6, [0x04]: D5~D0 在高 6 位 */
    uint16_t raw = ((uint16_t)buf[0] << 6) | (buf[1] >> 2);
    return raw & 0x3FFF;
}

float MT6701_ReadDegrees(void) {
    return (float)MT6701_ReadRaw() * MT6701_LSB_DEG;
}

float MT6701_ReadRadians(void) {
    return (float)MT6701_ReadRaw() * (6.283185307179586f / MT6701_CPR);
}

/* 多圈跟踪状态 (文件级, 供 GetTurns/ResetTurns 访问) */
static float   s_last_angle = 0.0f;
static int32_t s_turn_cnt   = 0;
static uint8_t s_turn_first = 1;

float MT6701_ReadMultiTurn(int32_t *turns) {
    float current = MT6701_ReadDegrees();

    /* 无效读数保护: I2C 读失败时 ReadDegrees 返回 0.0 (合法角度!),
       不能用于圈数判定, 否则会误判回绕跳圈 */
    if (MT6701_GetConsecutiveErrors() > 0) {
        if (turns) *turns = s_turn_cnt;
        return current;                 /* 不更新 last_angle / turn_cnt */
    }

    if (s_turn_first) {
        s_last_angle = current;
        s_turn_first = 0;
    } else {
        float delta = current - s_last_angle;
        if (delta >  180.0f)      s_turn_cnt--;
        else if (delta < -180.0f) s_turn_cnt++;
        s_last_angle = current;
    }

    if (turns) *turns = s_turn_cnt;
    return current;                     /* 圈内角 0~360 */
}

int32_t MT6701_GetTurns(void) { return s_turn_cnt; }

void MT6701_ResetTurns(void) {
    s_turn_cnt   = 0;
    s_turn_first = 1;                   /* 下次读取重新建立参考 */
}

uint8_t MT6701_IsMagnetOK(void) {
    uint8_t status = 0;
    if (!g_inited) return 0;
    if (!mt6701_read_reg(MT6701_REG_STATUS, &status, 1)) return 0;
    return ((status & 0x01) == 0) ? 1 : 0;
}

uint8_t MT6701_IsDataUpdated(void) {
    uint8_t status = 0;
    if (!g_inited) return 0;
    if (!mt6701_read_reg(MT6701_REG_STATUS, &status, 1)) return 0;
    return (status & 0x02) ? 1 : 0;
}

int MT6701_SetZeroPosition(void) {
    if (!g_inited) return -1;
    uint16_t raw = MT6701_ReadRaw();

    uint8_t hi = (uint8_t)(raw >> 6);
    uint8_t lo = (uint8_t)((raw & 0x3F) << 2);

    if (!mt6701_write_reg(MT6701_REG_ZERO_MSB, hi)) return -2;
    if (!mt6701_write_reg(MT6701_REG_ZERO_LSB, lo)) return -2;
    return 0;
}

void MT6701_SetFilter(uint8_t level) {
    if (!g_inited) return;
    uint8_t ctrl = 0;
    if (!mt6701_read_reg(MT6701_REG_CTRL, &ctrl, 1)) return;

    ctrl &= ~MT6701_CTRL_FILTER_MASK;
    ctrl |= (level & MT6701_CTRL_FILTER_MASK);

    mt6701_write_reg(MT6701_REG_CTRL, ctrl);
}

/* ========================================================================= */
/*  健康监测                                                                  */
/* ========================================================================= */

uint32_t MT6701_GetErrorCount(void) { return g_err_count; }
uint32_t MT6701_GetConsecutiveErrors(void) { return g_err_consec; }

uint8_t MT6701_IsHealthy(void) {
    if (!g_inited) return 0;   /* 初始化失败(器件缺失) → 不健康 */
    return (g_err_consec < MT6701_ERR_THRESHOLD) ? 1 : 0;
}

uint8_t MT6701_CheckHealth(void) {
    static uint32_t s_next_try = 0;
    uint32_t now;
    uint8_t locked;

    /* 未初始化成功: 每 1s 重试一次, 返回 2=缺失 */
    if (!g_inited) {
        now = HAL_GetTick();
        if ((int32_t)(now - s_next_try) < 0) return 2;
        s_next_try = now + 1000u;
        return (MT6701_Init() == 0) ? 1 : 2;
    }

    if (g_err_consec < MT6701_ERR_THRESHOLD) return 0;   /* 偶发错误, 忽略 */

    /* 连续失败: 区分"总线锁死(BUSY)"与"器件无应答" */
    locked = (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_BUSY) ? 1 : 0;

    mt6701_bus_recover();
    g_err_consec = 0;

    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(MT6701_I2C_ADDR << 1), 3, 10) != HAL_OK)
        return 2;   /* 器件仍无应答 */

    return locked ? 1 : 0;
}
