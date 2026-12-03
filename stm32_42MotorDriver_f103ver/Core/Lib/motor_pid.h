/**
 ******************************************************************************
 * @file    motor_pid.h
 * @brief   步进电机位置闭环 PID — 物理单位版 (deg / deg·s⁻¹ / deg·s⁻²)
 *
 * 单位 (与细分无关):
 *   err          : deg
 *   vel_cmd/ref  : deg/s        (PID 输出/限幅后的期望角速度)
 *   max_speed    : deg/s
 *   max_accel    : deg/s²
 *   kp           : (deg/s)/deg
 *   ki           : (deg/s)/(deg·s)
 *   kd           : (deg/s)/(deg/s) = 无量纲
 *   filtered_vel : deg/s
 *   stiction_comp: deg/s
 *   vel_ff       : deg/s
 *
 * 细分只影响“deg/s → steps/s”的换算, 由 motor_stepper 的换算层负责,
 * 不再发生在 PID 内部, 因此切换细分无需重新缩放任何 PID 参数.
 *
 * 关键设计:
 *   - D 项 = -kd × 滤波后测量速度 (D-on-measurement), 目标改变无 kick
 *   - 积分: 条件积分 (输出饱和时不积) + 限幅, SETTLING/HOLDING 冻结
 *   - 状态机: DISABLED → MOVING → APPROACHING → SETTLING → HOLDING
 *   - SETTLING: 误差/实测速度已小则先制动, 参考速度也小后持续 settle_time 才锁定
 *   - 软限位: 目标角超出 [soft_min, soft_max] 时钳位; 仅约束目标命令,
 *             不是完整物理安全保护, 开环速度命令不受其限制
 ******************************************************************************
 */
#ifndef __MOTOR_PID_H
#define __MOTOR_PID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/*  电机/细分常量 (仅换算层与默认值使用)                                      */
/* ========================================================================= */
#define MOTOR_FULL_STEPS_PER_REV   200.0f   /* 42 步进电机: 200 全步/圈 (1.8°) */
#define MOTOR_MICROSTEPS           32       /* 默认细分 (MS1=High MS2=Low → 1/32) */
#define STEPS_PER_REV  (MOTOR_FULL_STEPS_PER_REV * MOTOR_MICROSTEPS)  /* 6400 */
#define DEG_PER_STEP   (360.0f / (float)STEPS_PER_REV)                 /* 0.05625 */
#define STEPS_PER_DEG  ((float)STEPS_PER_REV / 360.0f)                 /* 17.78 */

/* 保持判定阈值 (deg/s): 实测速度/参考/前馈都低于此值才允许进入 SETTLING/HOLDING */
#define MOTOR_PID_HOLD_VEL_THRESH  2.0f

/* ========================================================================= */
/*  状态机                                                                     */
/* ========================================================================= */
typedef enum {
    MOTOR_PID_DISABLED   = 0,  /* 控制关闭 */
    MOTOR_PID_MOVING,          /* 误差大, 按 PID 输出速度运行 */
    MOTOR_PID_APPROACHING,     /* 进入死区但仍在动 */
    MOTOR_PID_SETTLING,        /* 死区内低速时制动, 参考也低速后计时确认稳定 */
    MOTOR_PID_HOLDING,         /* 到位锁定: 停步, 保持转矩 */
} MotorPID_State;

/* ========================================================================= */
/*  位置模式 (单圈卷绕 / 连续多圈)                                             */
/* ========================================================================= */
#define MOTOR_PID_WRAP   1u   /* 单圈: 误差卷绕 ±180° (原行为, 默认) */
#define MOTOR_PID_CONT   0u   /* 连续: 多圈/直线, 不卷绕 */

/* ========================================================================= */
/*  控制器实例                                                                 */
/* ========================================================================= */
typedef struct {
    /* ── 参数 (物理单位) ── */
    float kp;             /* (deg/s)/deg */
    float ki;             /* (deg/s)/(deg·s) */
    float kd;             /* (deg/s)/(deg/s), 无量纲 */
    float d_alpha;        /* D 低通 0~1: 0=无滤波; 1=冻结速度估算(D 保持初值) */
    float max_speed;      /* 最大角速度 deg/s */
    float max_accel;      /* 最大角加速度 deg/s² */
    float deadband_enter; /* 进入锁定阈值 deg */
    float deadband_exit;  /* 退出锁定阈值 deg (exit > enter, 滞回) */
    float comp_max_err;   /* 静摩擦补偿窗口上界 deg */
    float stiction_comp;  /* 静摩擦补偿最小角速度 deg/s */
    float hold_velocity;  /* HOLDING 时输出 deg/s (默认 0) */
    float vel_ff;         /* 速度前馈 deg/s (CAN RPDO2) */
    float vel_meas_clamp; /* 测量速度异常限幅 deg/s (与 max_speed 分开) */
    float settle_time;    /* 到位确认时间 s (SETTLING → HOLDING) */
    float hold_vel_thresh;/* 保持判定速度阈值 deg/s */

    /* ── 软限位 ── */
    uint8_t soft_enable;  /* 1=启用目标角软限位 */
    float   soft_min;     /* deg */
    float   soft_max;     /* deg */

    /* ── 位置模式 ── */
    uint8_t pos_mode;     /* MOTOR_PID_WRAP(单圈) / MOTOR_PID_CONT(连续) */

    /* ── 状态 ── */
    uint8_t       enabled;
    MotorPID_State state;
    float   target;          /* deg (单圈 0~360 / 连续可负可多圈) */
    float   current;         /* deg, 最近测量 */
    float   integral;        /* deg·s */
    float   last_current;    /* deg, 用于测量微分 */
    float   filtered_vel;    /* deg/s, 滤波后测量速度 */
    float   vel_cmd;         /* deg/s, PID 原始输出 (限幅后) */
    float   vel_ref;         /* deg/s, 加速度限制后的期望速度 */
    float   p_term, i_term, d_term;  /* deg/s, 分项输出 (调试用) */
    float   settle_acc;      /* s, SETTLING 计时 */
    uint8_t output_saturated;        /* 输出是否饱和 (限幅) */
    uint8_t coord_dirty;     /* 1=模式刚切换, 等待用新坐标重基准 */
} MotorPID;

/* ========================================================================= */
/*  API                                                                       */
/* ========================================================================= */

/** @brief 初始化 (物理单位默认增益, 关闭状态) */
void  MotorPID_Init(MotorPID *p);

/** @brief float 是否有限 (拒绝 NaN/Inf; 供参数写入与外部校验使用) */
uint8_t MotorPID_IsFinite(float v);

/**
 * @brief 校验当前参数组合是否合法
 * @retval 1=合法, 0=非法 (非有限值/零速零加速/死区倒置/软限位区间非法)
 */
uint8_t MotorPID_Validate(const MotorPID *p);

/**
 * @brief 设置 PID 增益 (物理单位)
 * @retval 0=成功, -1=非法 (负数/非有限值, 保持原参数)
 */
int   MotorPID_SetGains(MotorPID *p, float kp, float ki, float kd);

/**
 * @brief 开始一次点到点运动: 设目标并使能, 清积分/斜坡/滤波 (无 kick)
 *        PTP 模式 / SDO 目标 / 串口 pos 使用
 */
void  MotorPID_SetTarget(MotorPID *p, float target_deg);

/**
 * @brief 周期更新参考 (跟踪模式): 只改目标并使能, 不清积分/斜坡/滤波
 *        供主机每周期下发同一轨迹时刻参考时使用
 * @note  前馈由调用者通过 MotorPID_SetFeedforward() 维护; 本函数保留 vel_ff.
 *        目标发生变化时退出SETTLING/HOLDING并清稳定计时；固定目标重复刷新不清计时。
 */
void  MotorPID_UpdateReference(MotorPID *p, float target_deg);

/**
 * @brief 设置速度前馈 (deg/s)。非有限值被忽略.
 * @note  生命周期: SetTarget/Disable/SetMode 会清零; UpdateReference 保留.
 *        不刷新前馈的定位命令必须用 SetTarget 或显式 ClearFeedforward().
 */
void  MotorPID_SetFeedforward(MotorPID *p, float ff_deg_per_sec);

/** @brief 清零速度前馈 */
void  MotorPID_ClearFeedforward(MotorPID *p);

/**
 * @brief 停止控制 (状态→DISABLED), 清零前馈, 目标对齐当前测量
 * @note  重新启动必须由上层显式下发新目标, 不会自动追旧目标.
 */
void  MotorPID_Disable(MotorPID *p);

/**
 * @brief 设置位置模式 (须在 SetTarget 之前 / 切模式时调用)
 * @param pos_mode MOTOR_PID_WRAP(单圈) / MOTOR_PID_CONT(连续)
 * @note  切模式会清前馈并把目标对齐到当前坐标系的测量值; 应用层应在下一次
 *        有效样本后用 MotorPID_RebasePosition() 做跨坐标系重基准.
 */
void  MotorPID_SetMode(MotorPID *p, uint8_t pos_mode);

/** @brief 按新坐标表示重基准当前/目标 (模式切换后防坐标突跳) */
void  MotorPID_RebasePosition(MotorPID *p, float angle_deg);

/** @brief 反馈中断/长间隔恢复后清微分历史, 避免速度尖峰 (不改目标) */
void  MotorPID_ResetFeedback(MotorPID *p, float angle_deg);

/**
 * @brief 设置软限位 (en=0 时不限制)
 * @retval 0=成功; -1=非法 (en=1 时非有限值或 max<=min), 参数保持不变
 * @note  软限位只钳位目标, 不是完整物理安全保护; 开环 SET_VEL 不受限制.
 *        在线收紧时会把已存在的旧目标立即钳入新区间.
 */
int   MotorPID_SetSoftLimits(MotorPID *p, uint8_t en, float min_deg, float max_deg);

/** @brief 查询目标角度 deg */
float MotorPID_GetTarget(const MotorPID *p);

/** @brief 查询当前误差 deg (按 pos_mode 卷绕/不卷绕) */
float MotorPID_GetError(const MotorPID *p);

/**
 * @brief 控制周期调用 (如 5ms): 角度 → PID → 更新 vel_cmd/vel_ref (deg/s)
 * @param angle_deg 机械角度
 * @param dt        实际控制周期 (秒), dt<=0 不计算微分
 */
void  MotorPID_Update(MotorPID *p, float angle_deg, float dt);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_PID_H */
