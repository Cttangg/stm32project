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
 *
 * 注意:
 *   - 角度双字节连续读取是否被所有芯片版本/时序支持, 仍需硬件核实.
 *   - 零位/迟滞寄存器位于 0x32/0x33/0x34, 本驱动不实现写入 (避免盲写保留位).
 *   - 未初始化/读失败必须通过 MT6701_Sample.valid 区分, 不能把 0° 当作失败.
 ******************************************************************************
 */
#include "mt6701.h"
#include "main.h"

extern I2C_HandleTypeDef hi2c1;

/* ========================================================================= */
/*  常量                                                                      */
/* ========================================================================= */
/*
 * 单次寄存器读的阻塞上限。100kHz 下读 2 字节只需 <1ms, 10ms 足够覆盖
 * 正常时钟拉伸; 恢复流程 (9 脉冲 + STOP) 约 21ms, 由健康巡检先停机后执行，
 * 且 1s 限频。仍无法做到完全非阻塞, 这是本驱动的明确限制。
 */
#define MT6701_I2C_TIMEOUT  10U   /* ms */

/* ========================================================================= */
/*  内部状态                                                                  */
/* ========================================================================= */
static uint8_t g_inited = 0;

static volatile uint32_t g_err_count  = 0;   /* 累计读失败 */
static volatile uint32_t g_err_consec = 0;   /* 连续读失败 */

/* 多圈跟踪状态 (文件级, 供 GetTurns/ResetTurns 访问) */
static float    s_last_angle = 0.0f;
static uint16_t s_last_raw   = 0;
static int32_t  s_turn_cnt   = 0;
static uint8_t  s_turn_first = 1;
static uint8_t  s_turns_bad  = 0;   /* 长间隔锁存: 只能显式重建清除 */
static uint8_t  s_have_tick  = 0;
static uint32_t s_last_tick  = 0;
static MT6701_Sample s_last_sample;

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
    /* 9 脉冲恢复后 HAL 软件状态可能仍停留在 BUSY, 同步回 READY */
    hi2c1.State = HAL_I2C_STATE_READY;
    hi2c1.ErrorCode = 0;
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
    g_err_consec = 0;   /* 只由真实寄存器读成功清零 */
    return 1;
}

/** 读角度原始值; 未初始化/失败均计入错误计数 */
static uint8_t mt6701_read_raw(uint16_t *raw) {
    uint8_t buf[2];

    if (!g_inited) {
        g_err_count++;
        g_err_consec++;
        return 0;
    }
    if (!mt6701_read_reg(MT6701_REG_ANGLE_MSB, buf, 2)) return 0;

    *raw = (uint16_t)((((uint16_t)buf[0] << 6) | (buf[1] >> 2)) & 0x3FFFu);
    return 1;
}

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */

int MT6701_Init(void) {
    /* 总线恢复: 设备热插拔可能导致 I2C 外设 BUSY 卡死, 9 脉冲 + STOP 清除 */
    mt6701_bus_recover();

    /* 验证器件存在: 地址 0x06 应答 (WHOAMI 无可靠手册依据, 不用作校验) */
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(MT6701_I2C_ADDR << 1), 3, 10) != HAL_OK) {
        g_inited = 0;
        return -1;
    }

    g_err_count = 0;
    g_err_consec = 0;
    g_inited = 1;
    return 0;
}

uint16_t MT6701_ReadRaw(void) {
    uint16_t raw;
    if (!mt6701_read_raw(&raw)) return 0;
    return raw;
}

float MT6701_ReadDegrees(void) {
    uint16_t raw;
    if (!mt6701_read_raw(&raw)) return 0.0f;
    return (float)raw * MT6701_LSB_DEG;
}

float MT6701_ReadRadians(void) {
    uint16_t raw;
    if (!mt6701_read_raw(&raw)) return 0.0f;
    return (float)raw * (6.283185307179586f / MT6701_CPR);
}

uint8_t MT6701_ReadSample(MT6701_Sample *out) {
    MT6701_Sample s;
    uint32_t now;
    uint16_t raw;
    float current;

    if (!out) return 0;

    s.valid          = 0;
    s.initialized    = g_inited;
    s.turns_trusted  = 0;
    s.tick_ms        = HAL_GetTick();
    s.raw            = s_last_raw;
    s.angle_deg      = s_last_angle;
    s.turns          = s_turn_cnt;
    s.continuous_deg = s_last_angle + (float)s_turn_cnt * 360.0f;

    if (!mt6701_read_raw(&raw)) {
        /* 时间戳在读取完成后采集, 不掩盖本次阻塞耗时 */
        s.tick_ms = HAL_GetTick();
        s_last_sample = s;          /* 无效样本不改变多圈状态 */
        *out = s;
        return 0;
    }

    /* I2C 读取完成时刻才是样本时间 */
    now = HAL_GetTick();
    current = (float)raw * MT6701_LSB_DEG;
    s.valid = 1;
    s.raw   = raw;

    if (s_turn_first) {
        s_last_angle = current;
        s_turn_first = 0;
        s.turns_trusted = (uint8_t)(s_turns_bad == 0u);
    } else if (s_have_tick &&
               (uint32_t)(now - s_last_tick) > MT6701_TURN_GAP_MS) {
        /* 长间隔可能跨越整圈: 锁存坐标失效, 正常样本不得自动恢复可信 */
        s_last_angle    = current;
        s_turns_bad     = 1u;
        s.turns_trusted = 0;
    } else if (s_turns_bad) {
        /* 已锁存: 保持圈内角可用, 但不再累计/猜测圈数 */
        s_last_angle    = current;
        s.turns_trusted = 0;
    } else {
        float delta = current - s_last_angle;
        if (delta >  180.0f)      s_turn_cnt--;
        else if (delta < -180.0f) s_turn_cnt++;
        s_last_angle    = current;
        s.turns_trusted = 1;
    }

    s_last_raw = raw;
    s_last_tick = now;
    s_have_tick = 1;
    s.tick_ms = now;

    s.angle_deg      = s_last_angle;
    s.turns          = s_turn_cnt;
    s.continuous_deg = s_last_angle + (float)s_turn_cnt * 360.0f;

    s_last_sample = s;
    *out = s;
    return 1;
}

float MT6701_ReadMultiTurn(int32_t *turns) {
    MT6701_Sample s;
    uint8_t ok = MT6701_ReadSample(&s);
    if (turns) *turns = s.turns;
    return ok ? s.angle_deg : 0.0f;
}

int32_t MT6701_GetTurns(void) { return s_turn_cnt; }

float MT6701_GetContinuousDegrees(void) {
    return s_last_angle + (float)s_turn_cnt * 360.0f;
}

uint8_t MT6701_GetLastSample(MT6701_Sample *out) {
    if (!out) return 0;
    *out = s_last_sample;
    return s_last_sample.valid;
}

int MT6701_ReestablishTurns(int32_t turns) {
    s_turn_cnt   = turns;
    s_turn_first = 1;                   /* 下一有效样本重新建立参考 */
    s_turns_bad  = 0;                   /* 显式解除坐标失效锁存 */
    s_have_tick  = 0;

    /* 让 GetLastSample/连续角立即反映新的显式基准 */
    s_last_sample.turns          = turns;
    s_last_sample.turns_trusted  = s_last_sample.valid ? 1u : 0u;
    s_last_sample.continuous_deg = s_last_angle + (float)turns * 360.0f;
    return 0;
}

void MT6701_ResetTurns(void) {
    (void)MT6701_ReestablishTurns(0);
}

/* 以下非角度寄存器 API 官方依据不足, 明确返回“不支持”, 不盲写保留寄存器 */
uint8_t MT6701_IsMagnetOK(void)     { return 0; }
uint8_t MT6701_IsDataUpdated(void)  { return 0; }
int     MT6701_SetZeroPosition(void){ return -3; }
void    MT6701_SetFilter(uint8_t level) { (void)level; }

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
    static uint32_t s_next_try     = 0;
    static uint32_t s_next_recover = 0;
    uint32_t now;
    uint8_t locked;
    uint16_t raw;

    /* 未初始化成功: 每 1s 重试一次; 成功仅返回 0, 不伪造“锁死恢复” */
    if (!g_inited) {
        now = HAL_GetTick();
        if ((int32_t)(now - s_next_try) < 0) return 2;
        s_next_try = now + 1000u;
        if (MT6701_Init() != 0) return 2;
        /* ACK 不等于有效角度: 必须真实读到角度样本才认为恢复 */
        if (!mt6701_read_raw(&raw)) {
            g_err_consec = MT6701_ERR_THRESHOLD;
            return 2;
        }
        g_err_consec = 0;
        return 0;
    }

    if (g_err_consec < MT6701_ERR_THRESHOLD) return 0;   /* 偶发错误, 忽略 */

    /* 限制恢复频率, 避免 50ms 巡检反复执行 ~21ms 的阻塞恢复 */
    now = HAL_GetTick();
    if ((int32_t)(now - s_next_recover) < 0) return 2;
    s_next_recover = now + 1000u;

    /* 以硬件 BUSY 位判断总线是否锁死, 不只看 HAL 软件 State */
    locked = (hi2c1.Instance->SR2 & I2C_SR2_BUSY) ? 1u : 0u;

    mt6701_bus_recover();

    /* 恢复后必须能真正读回角度, 不能仅凭设备 ACK 清零健康状态 */
    if (!mt6701_read_raw(&raw)) {
        g_err_consec = MT6701_ERR_THRESHOLD;
        return 2;
    }
    return locked ? 1u : 0u;
}
