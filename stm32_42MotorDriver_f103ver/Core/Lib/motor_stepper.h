/**
 ******************************************************************************
 * @file    motor_stepper.h
 * @brief   步进脉冲引擎 — 硬件定时器产生 STEP, 非阻塞
 *
 * 职责:
 *   - 用 TIM3 Update 中断翻转 STEP 引脚 (STEP 为普通 GPIO, 用 ISR 翻转)
 *   - 由 velocity_ref 动态设置 STEP 频率 (steps/s)
 *   - 方向切换状态机 (停表→设 DIR→定时器首个周期提供 setup time→重启)
 *   - MoveSteps: 手动走 N 步 (非阻塞, 到目标自动停)
 *
 * 定时器配置 (CubeMX TIM3):
 *   APB1 定时器时钟 72MHz, PSC/ARR 动态计算, 更新率 = 2 × 步率
 *   (每个更新翻转一次, 一个步进 = 高电平 + 低电平)
 ******************************************************************************
 */
#ifndef __MOTOR_STEPPER_H
#define __MOTOR_STEPPER_H

#include "tmc2209.h"
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/*  方向极性 (闭环负反馈: 正速度必须使编码器角度增大)                          */
/*   0 = 正速度 → DIR=CCW, 负速度 → DIR=CW  (默认)                             */
/*   1 = 正速度 → DIR=CW,  负速度 → DIR=CCW (反向; 换相/换编码器方向时使用)    */
/*   若设目标角增大而电机反跑 (闭环发散), 翻转此宏即可.                        */
/* ========================================================================= */
#define MOTOR_DIR_INVERT  0

/** @brief 初始化 STEP 定时器 + NVIC (在 TMC2209_Init 之后调用) */
void MotorStepper_Init(TMC2209_HandleTypeDef *motor, TIM_HandleTypeDef *htim);

/**
 * @brief 设置当前每圈步数 (由细分决定: 200 × microstep)
 *        切换细分后调用, 换算层据此把 deg/s 转 steps/s
 */
void MotorStepper_SetStepsPerRev(uint32_t steps_per_rev);

/** @brief 查询当前每圈步数 */
uint32_t MotorStepper_GetStepsPerRev(void);

/**
 * @brief 设置 STEP 速度 (物理单位, 非阻塞)
 * @param deg_per_sec 正=角度增大, 负=角度减小, 0=停止
 *                    内部按 steps_per_rev 换算为 steps/s
 */
void MotorStepper_SetVelocityDeg(float deg_per_sec);

/**
 * @brief 设置 STEP 速度 (步频单位, 非阻塞; 开环命令用)
 * @param steps_per_sec 正=角度增大, 负=角度减小, 0=停止
 * @note  连续速度会清除任何残留的有限步数目标; 方向以硬件 DIR 实际状态为准.
 */
void MotorStepper_SetVelocity(float steps_per_sec);

/**
 * @brief 手动走 N 步 (非阻塞, 用当前 DIR 方向)
 * @param steps 步数
 * @param rate  步率 (steps/s)
 *              到目标步数后 ISR 先补完低电平边沿再停表
 */
void MotorStepper_MoveSteps(uint32_t steps, float rate);

/**
 * @brief 安全改方向: 停表/STEP 拉低/清目标后再写 DIR
 * @note  运动过程中禁止直接调用 TMC2209_SetDirection(), 否则会破坏脉冲时序.
 */
void MotorStepper_SetDirection(TMC2209_Dir dir);

/** @brief 停止 STEP (定时器禁用, STEP 引脚拉低, 清有限目标) */
void MotorStepper_Stop(void);

/** @brief 1=定时器正在输出脉冲 */
uint8_t MotorStepper_IsRunning(void);

/** @brief 累计步数 (ISR 递增) */
uint32_t MotorStepper_GetSteps(void);

/** @brief TIM3 更新中断服务 (由 ISR 调用, 极短) */
void MotorStepper_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_STEPPER_H */
