/**
 ******************************************************************************
 * @file    motor_stepper.c
 * @brief   步进脉冲引擎 — TIM3 硬件定时器产生 STEP, 非阻塞
 *
 * 原理:
 *   - 每个 TIM3 更新中断翻转一次 STEP 引脚
 *   - 一个步进 = 一次高电平 + 一次低电平 = 2 个更新周期
 *   - 步率 steps/s → 更新率 = 2×steps/s → 动态算 PSC/ARR
 *
 * 改速语义 (STM32 TIM 预装载):
 *   - 初始化时启用 ARPE: PSC/ARR 都在更新事件装载, 不再出现“PSC 旧周期 +
 *     ARR 新周期”的混合周期.
 *   - 主循环只做浮点/除法计算, 把目标 PSC/ARR 写入 pending;
 *     短临界区提交, 在下一个更新事件由 ISR 写入预装载寄存器, 再下一个
 *     更新事件原子生效.
 *   - 实际生效与已预装载参数分开记录；提速比较PSC/ARR的完整周期。
 *   - 若目标频率明显高于当前或即将生效频率 (>2×), 为避免低速时等待过久, 在临界区
 *     停表 → 写 PSC/ARR → UG 装载 → 清 UIF/NVIC pending → 重启. 计数器
 *     归零但 g_phase/STEP 电平/累计步数保持不变, 不产生额外或丢失步进.
 *   - 同速请求不写寄存器.
 *
 * 方向切换: 停表 → STEP 拉低 → 设 DIR → 定时器首个周期提供 setup time → 重启.
 * 末步: 到达有限目标后先补完低电平边沿, 再停表.
 ******************************************************************************
 */
#include "motor_stepper.h"
#include "motor_limits.h"

/* TIM3 定时器时钟 (APB1=36MHz, ×2 = 72MHz) */
#define STEP_TIM_CLK    72000000UL
#define STEP_RATE_MAX   50000.0f
#define STEP_RATE_MIN   0.01f

static TMC2209_HandleTypeDef *g_motor = 0;
static TIM_HandleTypeDef     *g_htim  = 0;
static volatile uint8_t  g_phase     = 0;      /* 0→STEP 高(步进), 1→STEP 低 */
static volatile uint8_t  g_timer_on  = 0;      /* 定时器正在计数 */
static float    g_step_rate = 0.0f;            /* 最近请求步率 steps/s */
static uint32_t g_steps_per_rev = 6400u;       /* 当前每圈步数 (默认 200×32) */
static volatile uint32_t g_step_count   = 0;   /* 累计步数 */
static volatile uint32_t g_target_steps = 0;   /* 有限运动目标 (按无符号差值比较) */
static volatile uint8_t  g_move_active  = 0;   /* 1=有限步数运动 */
static volatile uint8_t  g_finish_pending = 0; /* 已到目标, 等待补完低电平 */

/* 预装载提交 (只在主循环写 pending, 在更新 ISR 应用) */
static volatile uint8_t  g_pending_valid = 0;
static volatile uint32_t g_pending_psc = 0;
static volatile uint32_t g_pending_arr = 0;
/* ISR写入预装载不等于立即生效，必须等下一次更新事件。 */
static volatile uint8_t  g_preload_valid = 0;
static volatile uint32_t g_preload_psc = 0;
static volatile uint32_t g_preload_arr = 0;
static volatile uint32_t g_active_psc = 0;
static volatile uint32_t g_active_arr = 0;

static uint64_t period_ticks(uint32_t psc, uint32_t arr) {
    return ((uint64_t)psc + 1u) * ((uint64_t)arr + 1u);
}

static uint32_t stepper_lock(void) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}
static void stepper_unlock(uint32_t primask) {
    if (!primask) __enable_irq();
}

static void step_pin_set(void) {
    HAL_GPIO_WritePin(g_motor->pins.step.port, g_motor->pins.step.pin, GPIO_PIN_SET);
}
static void step_pin_reset(void) {
    HAL_GPIO_WritePin(g_motor->pins.step.port, g_motor->pins.step.pin, GPIO_PIN_RESET);
}

static float limit_step_rate(float rate) {
    float cap = MOTOR_HW_MAX_SPEED_DPS * (float)g_steps_per_rev / 360.0f;
    if (cap > STEP_RATE_MAX) cap = STEP_RATE_MAX;
    return rate > cap ? cap : rate;
}

static uint8_t rate_finite(float v) {
    union { float f; uint32_t u; } x;
    x.f = v;
    return (uint8_t)(((x.u >> 23) & 0xFFu) != 0xFFu);
}

/* 计算 PSC/ARR, 使更新率 = 2×rate; ARR 保证 ≤65535 (主循环执行, 不进 ISR) */
static void stepper_calc(float rate, uint32_t *psc, uint32_t *arr) {
    uint64_t d;
    double period;

    if (rate < STEP_RATE_MIN) rate = STEP_RATE_MIN;
    if (rate > STEP_RATE_MAX) rate = STEP_RATE_MAX;

    period = (double)STEP_TIM_CLK / (2.0 * (double)rate);
    d = (uint64_t)period;
    if ((double)d < period) d++; /* 向低频方向取整, 不突破硬上限 */
    if (d < 2u) d = 2u;

    *psc = (uint32_t)((d + 65535u) / 65536u) - 1u;
    if (*psc > 65535u) *psc = 65535u;
    *arr = (uint32_t)(d / ((uint64_t)*psc + 1u)) - 1u;
    if (*arr > 65535u) *arr = 65535u;
}

static void stepper_clear_finite(void) {
    g_move_active    = 0;
    g_target_steps   = 0;
    g_finish_pending = 0;
}

/* 调用者必须已进入临界区 (IRQ 关闭) */
static void stepper_start(float rate) {
    uint32_t psc, arr;
    rate = limit_step_rate(rate);
    stepper_calc(rate, &psc, &arr);

    __HAL_TIM_DISABLE(g_htim);
    __HAL_TIM_SET_PRESCALER(g_htim, psc);
    __HAL_TIM_SET_AUTORELOAD(g_htim, arr);
    __HAL_TIM_SET_COUNTER(g_htim, 0);
    g_htim->Instance->EGR = TIM_EGR_UG;      /* 装载 PSC/ARR (同时置 UIF) */
    __HAL_TIM_CLEAR_FLAG(g_htim, TIM_FLAG_UPDATE);
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);     /* 清 UG/NVIC 竞争遗留 pending */

    g_pending_valid = 0;
    g_preload_valid = 0;
    g_active_psc = psc;
    g_active_arr = arr;
    g_phase      = 0;
    step_pin_reset();
    g_timer_on  = 1;
    g_step_rate = rate;
    __HAL_TIM_ENABLE(g_htim);
}

/* 明显提速时强制安全重装: 停表/写寄存器/UG/清 pending/重启.
   保留 g_phase 与累计步数; 计数器归零, 不产生边沿. 调用者已进入临界区. */
static void stepper_force_reload(float rate, uint32_t psc, uint32_t arr) {
    __HAL_TIM_DISABLE(g_htim);
    __HAL_TIM_SET_PRESCALER(g_htim, psc);
    __HAL_TIM_SET_AUTORELOAD(g_htim, arr);
    __HAL_TIM_SET_COUNTER(g_htim, 0);
    g_htim->Instance->EGR = TIM_EGR_UG;      /* PSC/ARR 立即装载, CNT 归零 */
    __HAL_TIM_CLEAR_FLAG(g_htim, TIM_FLAG_UPDATE);
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);

    g_pending_valid = 0;
    g_preload_valid = 0;
    g_active_psc = psc;
    g_active_arr = arr;
    g_step_rate  = rate;
    __HAL_TIM_ENABLE(g_htim);
}

/* 运行中改速: 计算在调用者, 提交在临界区. 调用者必须已进入临界区. */
static void stepper_set_rate(float rate) {
    uint32_t psc, arr;
    rate = limit_step_rate(rate);
    stepper_calc(rate, &psc, &arr);

    if (!g_timer_on) {
        stepper_start(rate);
        return;
    }

    /* PSC可跨越很大范围，不能只比较ARR。也要撤销即将生效的极低速预装载。
       先比较完整周期再判断重复请求，避免重复命令绕过必要的安全重装。 */
    uint64_t new_ticks = period_ticks(psc, arr);
    if (new_ticks * 2u < period_ticks(g_active_psc, g_active_arr) ||
        (g_preload_valid && new_ticks * 2u < period_ticks(g_preload_psc, g_preload_arr))) {
        stepper_force_reload(rate, psc, arr);
        return;
    }

    /* 同速/已排队/已预装载同值: 不动寄存器，避免反复清CNT造成低速饥饿。 */
    if (g_pending_valid) {
        if (g_pending_psc == psc && g_pending_arr == arr) {
            g_step_rate = rate;
            return;
        }
    } else if (g_preload_valid) {
        if (g_preload_psc == psc && g_preload_arr == arr) {
            g_step_rate = rate;
            return;
        }
    } else if (g_active_psc == psc && g_active_arr == arr) {
        g_step_rate = rate;
        return;
    }

    g_pending_psc   = psc;
    g_pending_arr   = arr;
    g_pending_valid = 1;
    g_step_rate     = rate;
}

void MotorStepper_Init(TMC2209_HandleTypeDef *motor, TIM_HandleTypeDef *htim) {
    g_motor     = motor;
    g_htim      = htim;
    g_phase     = 0;
    g_timer_on  = 0;
    g_step_rate = 0.0f;
    g_step_count   = 0;
    g_pending_valid = 0;
    g_preload_valid = 0;
    g_preload_psc = g_preload_arr = 0;
    g_active_psc = g_active_arr = 0;
    stepper_clear_finite();

    /* STEP 引脚初始低 (idle) */
    step_pin_reset();

    /* 运行期改速需要 ARR 预装载 (生成配置为 DISABLE, 在受保护的库初始化中开启) */
    htim->Instance->CR1 |= TIM_CR1_ARPE;

    /* 使能 TIM3 更新中断 + NVIC (优先级低于 DMA0/UART1, 避免干扰收发) */
    __HAL_TIM_ENABLE_IT(htim, TIM_IT_UPDATE);
    HAL_NVIC_SetPriority(TIM3_IRQn, 3, 0);
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);

    MotorStepper_Stop();
}

void MotorStepper_SetStepsPerRev(uint32_t steps_per_rev) {
    if (steps_per_rev < 200u) steps_per_rev = 200u;   /* 至少一个整步 */
    if (steps_per_rev != g_steps_per_rev && g_timer_on) MotorStepper_Stop();
    g_steps_per_rev = steps_per_rev;
}

uint32_t MotorStepper_GetStepsPerRev(void) {
    return g_steps_per_rev;
}

/* 物理单位 → 步频 换算层: steps/s = (deg/s) × (steps/rev) / 360 */
void MotorStepper_SetVelocityDeg(float deg_per_sec) {
    MotorStepper_SetVelocity(deg_per_sec * (float)g_steps_per_rev / 360.0f);
}

void MotorStepper_SetVelocity(float steps_per_sec) {
    TMC2209_Dir dir;
    float rate;
    uint32_t primask;

    if (!g_motor || !g_htim) return;
    if (!rate_finite(steps_per_sec) || steps_per_sec == 0.0f) {
        MotorStepper_Stop();
        return;
    }

    if (steps_per_sec > 0.0f) {
        dir  = MOTOR_DIR_INVERT ? TMC2209_DIR_CW  : TMC2209_DIR_CCW;
        rate = steps_per_sec;
    } else {
        dir  = MOTOR_DIR_INVERT ? TMC2209_DIR_CCW : TMC2209_DIR_CW;
        rate = -steps_per_sec;
    }

    primask = stepper_lock();

    /* 以硬件 DIR 实际状态为准, 避免 shell/CAN 改 DIR 后缓存分裂 */
    if ((uint8_t)dir != g_motor->dir) {
        /* 先安全停表并补低电平, 再改 DIR, 防止破坏当前脉冲时序 */
        __HAL_TIM_DISABLE(g_htim);
        __HAL_TIM_CLEAR_FLAG(g_htim, TIM_FLAG_UPDATE);
        HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
        g_timer_on = 0;
        g_phase    = 0;
        g_pending_valid = 0;
        g_preload_valid = 0;
        step_pin_reset();
        TMC2209_SetDirection(g_motor, dir);
    }

    /* 连续速度模式: 清除任何残留有限步数目标 */
    stepper_clear_finite();
    stepper_set_rate(rate);

    stepper_unlock(primask);
}

void MotorStepper_MoveSteps(uint32_t steps, float rate) {
    uint32_t primask;

    if (!g_motor || !g_htim) return;
    if (steps == 0u || !rate_finite(rate) || rate <= 0.0f) return;

    primask = stepper_lock();

    /* 按无符号差值判断剩余步数, 步数回绕仍能正确停止 */
    g_target_steps   = g_step_count + steps;
    g_finish_pending = 0;
    g_move_active    = 1;
    stepper_set_rate(rate);   /* 用当前 DIR, 不改变方向 */

    stepper_unlock(primask);
}

void MotorStepper_SetDirection(TMC2209_Dir dir) {
    MotorStepper_Stop();
    if (g_motor) TMC2209_SetDirection(g_motor, dir);
}

void MotorStepper_Stop(void) {
    uint32_t primask = stepper_lock();

    if (g_htim) {
        __HAL_TIM_DISABLE(g_htim);
        __HAL_TIM_CLEAR_FLAG(g_htim, TIM_FLAG_UPDATE);
        HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
    }
    g_phase     = 0;
    g_timer_on  = 0;
    g_step_rate = 0.0f;
    g_pending_valid = 0;
    g_preload_valid = 0;
    stepper_clear_finite();
    step_pin_reset();          /* STEP 拉低 idle, 保证最后一个脉冲有下降沿 */

    stepper_unlock(primask);
}

uint8_t MotorStepper_IsRunning(void) {
    return g_timer_on;
}

uint32_t MotorStepper_GetSteps(void) {
    return g_step_count;
}

/* TIM3 更新中断. 极短: 翻转引脚 + 计数 + 整数寄存器提交; 无浮点/除法/日志 */
void MotorStepper_IRQHandler(void) {
    if (__HAL_TIM_GET_FLAG(g_htim, TIM_FLAG_UPDATE)) {
        __HAL_TIM_CLEAR_FLAG(g_htim, TIM_FLAG_UPDATE);

        /* 本次UEV已把上一轮预装载装入影子寄存器，现在才更新实际生效记录。 */
        if (g_timer_on && g_preload_valid) {
            g_active_psc = g_preload_psc;
            g_active_arr = g_preload_arr;
            g_preload_valid = 0;
        }

        if (g_phase == 0u) {
            step_pin_set();                      /* 上升沿 = 一步 */
            g_step_count++;
            if (g_move_active &&
                (uint32_t)(g_target_steps - g_step_count) == 0u) {
                g_finish_pending = 1;            /* 等低电平收尾后再停 */
            }
            g_phase = 1;
        } else {
            step_pin_reset();                    /* 完整低电平 */
            g_phase = 0;
            if (g_finish_pending) {
                g_finish_pending = 0;
                g_move_active    = 0;
                g_target_steps   = 0;
                __HAL_TIM_DISABLE(g_htim);
                g_timer_on  = 0;
                g_step_rate = 0.0f;
                g_pending_valid = 0;
                g_preload_valid = 0;
            }
        }

        /* 在本更新事件写入下一周期的 PSC/ARR, 两者一起在下一更新原子生效 */
        if (g_timer_on && g_pending_valid) {
            __HAL_TIM_SET_PRESCALER(g_htim, g_pending_psc);
            __HAL_TIM_SET_AUTORELOAD(g_htim, g_pending_arr);
            g_preload_psc = g_pending_psc;
            g_preload_arr = g_pending_arr;
            g_preload_valid = 1;
            g_pending_valid = 0;
        }
    }
}

/* TIM3 中断向量由 stm32f1xx_it.c 生成, 其 USER CODE 中调用 MotorStepper_IRQHandler() */
