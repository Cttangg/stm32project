/**
 ******************************************************************************
 * @file    xyz_motion_config.h
 * @brief   XYZ 工作范围、控制与运动判定配置
 *
 * 机械约定 (与现有 CLI 行为一致, 不是已实测行程):
 *   X = 节点 1 + 2 (v1.4 组 1)   Y = 节点 3   Z = 节点 4
 *   导程/方向/节点映射统一见 axis_mechanics.h，X/Y反向、Z正向。
 *   对外统一 mm; `axis` CLI 仍为 cm, 在 CLI 适配层乘 10.
 *
 * 行程范围沿用旧 CLI 的 ±1000 cm 安全截断 (仅防止明显异常输入, 不代表
 * 已验证机械行程). 需要真实行程时在此集中修改.
 ******************************************************************************
 */
#ifndef __XYZ_MOTION_CONFIG_H
#define __XYZ_MOTION_CONFIG_H

#include "axis_mechanics.h"

/* 旧 CLI 的输入安全范围 (cm -> mm), 非实测行程 */
#define XYZ_X_MIN_MM              0.0
#define XYZ_X_MAX_MM              10000.0
#define XYZ_Y_CLEARANCE_MM        (-16.0) /* 当前Y=8mm/rev，对应move 3 +2圈 */
#define XYZ_Y_MIN_MM              0.0
#define XYZ_Y_MAX_MM              10000.0
#define XYZ_Z_MIN_MM             (-10000.0)
#define XYZ_Z_MAX_MM              10000.0

/* 自动配置值 (与旧 CLI 一致; 0x2305 保持从机原值) */
#define XYZ_CFG_VEL_MEAS_CLAMP    3000.0f   /* 0x200C °/s */

/* 速度/加速度/位置与速度容差集中在motion_params.c；此处只定义时序。 */
#define XYZ_SETTLE_WINDOW_MS      100u
#define XYZ_SETTLE_SAMPLES        2u

/* 手动静止判定 */
#define XYZ_ZERO_VEL_DPS          2.0

/* 超时 (调用方可覆盖 total timeout; 其余为模块内部上限) */
#define XYZ_DEFAULT_TIMEOUT_MS    60000u
#define XYZ_CONFIG_TIMEOUT_MS     3000u
#define XYZ_ENABLE_TIMEOUT_MS     1500u

/* 自动配置单节点有界重试次数; 耗尽后等待节点重启/显式重新配置 */
#define XYZ_CFG_MAX_RETRIES       3u
#define XYZ_CFG_RETRY_DELAY_MS    200u
#define XYZ_CFG_QUIET_MS          500u   /* 最近 SET_ANGLE 后静默期, 避免运动中改参数 */

#endif /* __XYZ_MOTION_CONFIG_H */
