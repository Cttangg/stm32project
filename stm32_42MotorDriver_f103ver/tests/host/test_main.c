/* Host regression tests for basic driver fixes (no hardware required). */
#include "stub.h"
#include "motor_pid.h"
#include "motor_stepper.h"
#include "mt6701.h"
#include "motor_can.h"
#include "relay_control.h"
#include "motor_feedback.h"
#include "tmc2209.h"
#include <stdio.h>
#include <string.h>

static int g_fail;
static int g_checks;

#define CHECK(cond) do { \
    g_checks++; \
    if (!(cond)) { \
        g_fail++; \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    } \
} while (0)

#define CHECK_NEAR(a,b,eps) do { \
    float _a = (float)(a), _b = (float)(b), _e = (float)(eps); \
    float _d = _a > _b ? _a - _b : _b - _a; \
    g_checks++; \
    if (_d > _e) { \
        g_fail++; \
        printf("FAIL %s:%d: |%g - %g| > %g\n", __FILE__, __LINE__, _a, _b, _e); \
    } \
} while (0)

static float mk_nan(void) {
    union { uint32_t u; float f; } x;
    x.u = 0x7FC00000u;
    return x.f;
}
static float mk_inf(void) {
    union { uint32_t u; float f; } x;
    x.u = 0x7F800000u;
    return x.f;
}

/* ========================================================================= */
/*  PID                                                                       */
/* ========================================================================= */
static void test_pid_d_wrap(void) {
    MotorPID p;
    MotorPID_Init(&p);
    p.pos_mode = MOTOR_PID_WRAP;
    p.d_alpha = 0.0f;
    p.deadband_enter = 0.01f;
    MotorPID_SetTarget(&p, 0.1f);      /* last_current = current = 0 */
    MotorPID_Update(&p, 359.9f, 0.01f);
    CHECK_NEAR(p.filtered_vel, -10.0f, 0.01f);
    MotorPID_Update(&p, 0.1f, 0.01f);  /* 跨 0°, 差分应卷绕为 +0.2° */
    CHECK_NEAR(p.filtered_vel, 20.0f, 0.02f);
    CHECK(p.filtered_vel < 100.0f);    /* 不能出现 ~360°/dt 尖峰 */
}

static void test_pid_holding_exit(void) {
    MotorPID p;
    int i;
    MotorPID_Init(&p);
    p.settle_time = 0.0f;
    p.deadband_enter = 0.05f;
    p.deadband_exit = 0.50f;
    MotorPID_SetTarget(&p, 0.0f);
    for (i = 0; i < 5; i++) MotorPID_Update(&p, 0.0f, 0.01f);
    CHECK(p.state == MOTOR_PID_HOLDING);

    MotorPID_UpdateReference(&p, 2.0f);   /* 新跟踪参考必须退出保持 */
    CHECK(p.state == MOTOR_PID_MOVING);

    /* 重新回到 HOLDING, 再测试非零前馈 */
    MotorPID_SetTarget(&p, 0.0f);
    for (i = 0; i < 5; i++) MotorPID_Update(&p, 0.0f, 0.01f);
    CHECK(p.state == MOTOR_PID_HOLDING);
    MotorPID_SetFeedforward(&p, 10.0f);
    MotorPID_Update(&p, 0.0f, 0.01f);
    CHECK(p.state != MOTOR_PID_HOLDING);
}

static void hold_setup(MotorPID *p, uint8_t profile, float error) {
    MotorPID_Init(p);
    MotorProfile_LoadPID(p, MotorProfile_Get(profile));
    p->pos_mode = MOTOR_PID_CONT;
    p->current = p->last_current = -error;
    MotorPID_SetTarget(p, 0.0f);
}

static void test_pid_brake_then_hold_profiles(void) {
    const struct { uint8_t profile; float error; } cases[] = {
        {0,0.131f},{0,0.25f},{1,0.176f},{1,0.33f},{1,0.44f}
    };
    for (unsigned i=0;i<sizeof(cases)/sizeof(cases[0]);i++) for (int sign=-1;sign<=1;sign+=2) {
        MotorPID p;float error=cases[i].error*(float)sign;
        hold_setup(&p,cases[i].profile,error);
        p.vel_ref=p.kp*error; /* 日志中的静止残差，但参考速度仍高于2度/s */
        p.integral=0.75f;
        MotorPID_Update(&p,-error,0.005f);
        CHECK(p.state==MOTOR_PID_SETTLING);
        CHECK_NEAR(p.vel_cmd,0.0f,0.000001f);
        CHECK_NEAR(p.vel_ref,0.0f,0.000001f);
        CHECK_NEAR(p.integral,0.75f,0.000001f);
        CHECK(p.settle_acc==0.0f);
        unsigned ticks=0;
        while(p.state!=MOTOR_PID_HOLDING && ticks<50) {
            MotorPID_UpdateReference(&p,0.0f); /* 重复固定目标不重启计时 */
            MotorPID_Update(&p,-error,0.005f);ticks++;
        }
        CHECK(p.state==MOTOR_PID_HOLDING);
        CHECK(ticks*0.005f>=p.settle_time-0.00001f);
        CHECK(ticks*0.005f<=p.settle_time+0.011f);
        CHECK_NEAR(MotorPID_GetError(&p),error,0.00001f); /* 不靠缩小误差至隐含P门槛 */
        CHECK_NEAR(p.vel_ref,0.0f,0.000001f);
    }
}

static void test_pid_braking_waits_for_reference_stop(void) {
    MotorPID p;
    hold_setup(&p,1,0.33f);
    p.vel_ref=20.0f;p.max_accel=10.0f; /* 故意慢制动，不能提前报告保持 */
    MotorPID_Update(&p,-0.33f,0.005f);
    CHECK(p.state==MOTOR_PID_SETTLING);
    CHECK_NEAR(p.vel_ref,19.95f,0.0001f);
    for(unsigned i=0;i<30;i++)MotorPID_Update(&p,-0.33f,0.005f);
    CHECK(p.state==MOTOR_PID_SETTLING);
    CHECK(p.vel_ref>p.hold_vel_thresh && p.settle_acc==0.0f);
    p.vel_ref=1.0f;
    MotorPID_Update(&p,-0.33f,0.005f);
    CHECK(p.state==MOTOR_PID_SETTLING && p.settle_acc>0.0f);
    CHECK(p.vel_cmd==0.0f && p.vel_ref<1.0f);
}

static void test_pid_settling_interruption_guards(void) {
    MotorPID p;
    hold_setup(&p,1,0.33f);
    MotorPID_Update(&p,-0.33f,0.005f);
    p.settle_acc=0.09f;
    MotorPID_UpdateReference(&p,0.01f);
    CHECK(p.state==MOTOR_PID_MOVING && p.settle_acc==0.0f);
    CHECK_NEAR(p.target,0.01f,0.000001f);

    hold_setup(&p,1,0.33f);MotorPID_Update(&p,-0.33f,0.005f);
    p.settle_acc=0.09f;MotorPID_SetFeedforward(&p,10.0f);
    CHECK(p.state==MOTOR_PID_MOVING && p.settle_acc==0.0f);
    MotorPID_Update(&p,-0.33f,0.005f);
    CHECK(p.state!=MOTOR_PID_SETTLING && p.state!=MOTOR_PID_HOLDING);
    CHECK(p.vel_cmd!=0.0f);

    hold_setup(&p,1,0.33f);MotorPID_Update(&p,-0.33f,0.005f);
    p.settle_acc=0.09f;p.d_alpha=0.0f;
    MotorPID_Update(&p,-0.28f,0.005f); /* 实际运动10度/s，尚在位置死区也必须退出确认 */
    CHECK(p.state==MOTOR_PID_APPROACHING && p.settle_acc==0.0f);
    CHECK(p.filtered_vel>p.hold_vel_thresh);

    hold_setup(&p,1,0.33f);MotorPID_Update(&p,-0.33f,0.005f);
    p.settle_acc=0.09f;p.current=p.last_current=-0.49f;
    MotorPID_Update(&p,-0.49f,0.005f); /* 未越退出阈值，但越进入阈值，仍须重新定位 */
    CHECK(p.state==MOTOR_PID_MOVING && p.settle_acc==0.0f);
    CHECK(p.vel_cmd>0.0f);

    hold_setup(&p,1,0.33f);MotorPID_Update(&p,-0.33f,0.005f);
    MotorPID_Disable(&p);CHECK(p.state==MOTOR_PID_DISABLED && p.settle_acc==0.0f && p.vel_ref==0.0f);
    MotorPID_Update(&p,-0.33f,0.005f);CHECK(p.state==MOTOR_PID_DISABLED);
}

static void test_pid_settling_limits_and_tracking(void) {
    MotorPID p;
    hold_setup(&p,1,0.53f);MotorPID_Update(&p,-0.53f,0.005f);
    CHECK(p.state==MOTOR_PID_MOVING && p.vel_cmd>0.0f); /* 定时器问题不通过放宽死区掩盖 */
    hold_setup(&p,1,0.33f);p.current=p.last_current=0.0f;p.d_alpha=0.0f;
    MotorPID_Update(&p,-0.33f,0.005f); /* 高速经过死区不能提前制动保持 */
    CHECK(p.state!=MOTOR_PID_SETTLING && p.state!=MOTOR_PID_HOLDING);
    hold_setup(&p,1,0.2f);
    for(unsigned i=0;i<60;i++) {
        MotorPID_UpdateReference(&p,0.0001f*(float)(i+1));
        MotorPID_Update(&p,-0.2f,0.005f);
        CHECK(p.state!=MOTOR_PID_HOLDING); /* 每周期变化的目标不得沿用稳定计时 */
    }
    hold_setup(&p,1,0.33f);MotorPID_Update(&p,-0.33f,0.005f);
    float before=p.settle_acc;MotorPID_Update(&p,mk_nan(),0.005f);
    CHECK(p.state==MOTOR_PID_SETTLING && p.settle_acc==before);
}

static void test_pid_braking_preserves_holding_hysteresis(void) {
    for(uint8_t profile=0;profile<2;profile++) {
        MotorPID p;hold_setup(&p,profile,0.1f);
        for(unsigned i=0;i<50;i++)MotorPID_Update(&p,-0.1f,0.005f);
        CHECK(p.state==MOTOR_PID_HOLDING);
        float middle=(p.deadband_enter+p.deadband_exit)*0.5f;
        p.current=p.last_current=-middle;
        MotorPID_Update(&p,-middle,0.005f);
        CHECK(p.state==MOTOR_PID_HOLDING && p.vel_cmd==0.0f);
        p.current=p.last_current=-p.deadband_exit;
        MotorPID_Update(&p,-p.deadband_exit,0.005f);
        CHECK(p.state==MOTOR_PID_MOVING && p.vel_cmd>0.0f);
    }
}

static void test_pid_ff_lifecycle(void) {
    MotorPID p;
    MotorPID_Init(&p);

    MotorPID_SetFeedforward(&p, 5.0f);
    MotorPID_SetTarget(&p, 10.0f);
    CHECK_NEAR(p.vel_ff, 0.0f, 1e-6f);          /* 新定位清旧前馈 */

    MotorPID_SetFeedforward(&p, 5.0f);
    MotorPID_UpdateReference(&p, 11.0f);
    CHECK_NEAR(p.vel_ff, 5.0f, 1e-6f);          /* 跟踪参考保留当前前馈 */

    MotorPID_SetFeedforward(&p, 5.0f);
    MotorPID_Disable(&p);
    CHECK_NEAR(p.vel_ff, 0.0f, 1e-6f);          /* 停止清前馈 */
    CHECK(p.enabled == 0);

    MotorPID_SetFeedforward(&p, 5.0f);
    MotorPID_SetMode(&p, MOTOR_PID_CONT);
    CHECK_NEAR(p.vel_ff, 0.0f, 1e-6f);          /* 模式切换清前馈 */
}

static void test_pid_validation_and_soft(void) {
    MotorPID p;
    MotorPID_Init(&p);

    CHECK(MotorPID_Validate(&p) == 1);
    CHECK(MotorPID_IsFinite(mk_nan()) == 0);
    CHECK(MotorPID_IsFinite(mk_inf()) == 0);

    p.deadband_enter = 0.0f;
    CHECK(MotorPID_Validate(&p) == 0);
    p.deadband_enter = 0.05f;

    p.deadband_exit = 0.05f;
    CHECK(MotorPID_Validate(&p) == 0);
    p.deadband_exit = 0.5f;

    p.max_accel = 0.0f;
    CHECK(MotorPID_Validate(&p) == 0);
    p.max_accel = 5400.0f;

    /* d_alpha=0 是合法的无滤波值; 1 表示冻结速度估算(D 保持初值) */
    p.d_alpha = 0.0f;
    CHECK(MotorPID_Validate(&p) == 1);
    p.d_alpha = 1.0f;
    CHECK(MotorPID_Validate(&p) == 1);
    p.d_alpha = -0.1f;
    CHECK(MotorPID_Validate(&p) == 0);
    p.d_alpha = 1.1f;
    CHECK(MotorPID_Validate(&p) == 0);
    p.d_alpha = 0.8f;

    CHECK(MotorPID_SetGains(&p, mk_nan(), 0.0f, 0.0f) != 0);
    CHECK(MotorPID_SetGains(&p, -1.0f, 0.0f, 0.0f) != 0);

    CHECK(MotorPID_SetSoftLimits(&p, 1, 10.0f, 5.0f) != 0);
    CHECK_NEAR(p.soft_max, 360.0f, 1e-6f);      /* 非法写入不改旧值 */

    p.current = 50.0f;
    MotorPID_SetTarget(&p, 20.0f);
    CHECK(MotorPID_SetSoftLimits(&p, 1, 0.0f, 10.0f) == 0);
    CHECK_NEAR(p.target, 10.0f, 1e-6f);         /* 在线收紧立即钳旧目标 */
}

static void test_pid_disable_and_rebase(void) {
    MotorPID p;
    MotorPID_Init(&p);
    p.current = 30.0f;
    MotorPID_SetTarget(&p, 100.0f);
    MotorPID_Disable(&p);
    CHECK(p.enabled == 0);
    CHECK_NEAR(p.target, 30.0f, 1e-6f);         /* 不自动追旧目标 */

    p.enabled = 1;
    p.state = MOTOR_PID_HOLDING;
    MotorPID_RebasePosition(&p, 400.0f);        /* 跨坐标表示重基准 */
    CHECK_NEAR(p.current, 400.0f, 1e-6f);
    CHECK_NEAR(p.target, 400.0f, 1e-6f);
    CHECK(p.state == MOTOR_PID_MOVING);
}

/* ========================================================================= */
/*  Stepper                                                                   */
/* ========================================================================= */
static TIM_TypeDef g_tim_regs;
static TIM_HandleTypeDef g_htim = { &g_tim_regs };
static TMC2209_HandleTypeDef g_motor;

static void stepper_setup(void) {
    TMC2209_PinConfig cfg = {
        { GPIOA, GPIO_PIN_0 },
        { GPIOA, GPIO_PIN_5 },
        { GPIOA, GPIO_PIN_6 },
        { GPIOA, GPIO_PIN_7 },
        { GPIOA, GPIO_PIN_8 },
    };
    memset(&g_tim_regs, 0, sizeof(g_tim_regs));
    TMC2209_Init(&g_motor, &cfg);
    MotorStepper_Init(&g_motor, &g_htim);
}

static void irq_fire(void) {
    g_tim_regs.SR |= TIM_FLAG_UPDATE;
    MotorStepper_IRQHandler();
}

static void test_stepper_low_rate_not_starved(void) {
    int i;
    uint32_t arr0, psc0, cnt_before;

    stepper_setup();

    MotorStepper_SetVelocity(10.0f);           /* 半周期 50ms > 5ms */
    CHECK(MotorStepper_IsRunning());
    arr0 = g_tim_regs.ARR;
    psc0 = g_tim_regs.PSC;
    g_tim_regs.CNT = 3;

    for (i = 0; i < 20; i++) MotorStepper_SetVelocity(10.0f + 0.2f * (float)i);
    CHECK_NEAR((float)g_tim_regs.CNT, 3.0f, 0.0f);  /* 改速不清 CNT */
    CHECK(MotorStepper_IsRunning());

    /* 小幅变速只排队, 等更新事件由 ISR 写入预装载寄存器 */
    CHECK(g_tim_regs.ARR == arr0);
    irq_fire();                                     /* 模拟一次更新事件 */
    CHECK(g_tim_regs.ARR != arr0);

    /* CNT 大于“新 ARR”也不能提前生效: 未提交前活动 ARR 保持不变 */
    stepper_setup();
    MotorStepper_SetVelocity(10.0f);
    arr0 = g_tim_regs.ARR;
    g_tim_regs.CNT = 60000;
    cnt_before = MotorStepper_GetSteps();
    MotorStepper_SetVelocity(15.0f);                /* 新 ARR < CNT, 但 <2x 提速 */
    CHECK(g_tim_regs.ARR == arr0);                  /* 仍用旧 ARR 等待更新 */
    CHECK(MotorStepper_GetSteps() == cnt_before);
    irq_fire();
    CHECK(g_tim_regs.ARR != arr0);                  /* 更新事件后一起装载 */

    /* 跨 PSC 边界大幅提速: 安全重装, 保持相位/计数, 不额外计步 */
    stepper_setup();
    MotorStepper_SetVelocity(10.0f);
    irq_fire();                                     /* 上升沿, STEP=高, phase=1 */
    CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET);
    cnt_before = MotorStepper_GetSteps();
    psc0 = g_tim_regs.PSC;
    g_tim_regs.CNT = 1234;
    MotorStepper_SetVelocity(20000.0f);             /* 跨 PSC, >2x */
    CHECK(g_tim_regs.PSC != psc0);
    CHECK(g_tim_regs.CNT == 0);                     /* 安全重装归零 */
    CHECK(MotorStepper_GetSteps() == cnt_before);   /* 不产生额外边沿 */
    CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET); /* 相位保持 */
    irq_fire();                                     /* 补完低电平 */
    CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET);

    MotorStepper_Stop();
    CHECK(!MotorStepper_IsRunning());
}

static uint64_t timer_register_ticks(void) {
    return ((uint64_t)g_tim_regs.PSC + 1u) * ((uint64_t)g_tim_regs.ARR + 1u);
}

static void test_stepper_full_period_reload(void) {
    const float requested[] = {4.0f * 1600.0f / 360.0f, 57.59f * 1600.0f / 360.0f};
    for (unsigned i = 0; i < sizeof(requested) / sizeof(requested[0]); i++) {
        stepper_setup();
        MotorStepper_SetStepsPerRev(1600u);
        MotorStepper_SetVelocity(0.01f);
        uint64_t old_ticks = timer_register_ticks();
        CHECK(old_ticks > 3500000000ULL); /* 旧半周期约50秒 */
        g_tim_regs.CNT = 1234u; g_tim_regs.EGR = 0;
        MotorStepper_SetVelocity(requested[i]);
        CHECK((g_tim_regs.EGR & TIM_EGR_UG) != 0u);
        CHECK(g_tim_regs.CNT == 0u);
        CHECK(timer_register_ticks() * 2u < old_ticks);
        CHECK(MotorStepper_GetSteps() == 0u);
        CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET);
        g_tim_regs.EGR = 0; g_tim_regs.CNT = 321u;
        for (unsigned j = 0; j < 20; j++) MotorStepper_SetVelocity(requested[i]);
        CHECK(g_tim_regs.CNT == 321u && g_tim_regs.EGR == 0u);
        irq_fire(); CHECK(MotorStepper_GetSteps() == 1u);
        CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET);
        MotorStepper_SetVelocity(requested[i] * 4.0f); /* 高电平期间重装也不能额外计步 */
        CHECK(MotorStepper_GetSteps() == 1u);
        CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET);
        irq_fire(); CHECK(MotorStepper_GetSteps() == 1u);
        CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET);
    }
    stepper_setup();
    MotorStepper_SetVelocity(0.01f);
    g_tim_regs.EGR = 0; g_tim_regs.CNT = 234u;
    MotorStepper_SetVelocity(0.015f); /* 64位周期乘2不能溢出后误判为大幅提速 */
    CHECK(g_tim_regs.EGR == 0u && g_tim_regs.CNT == 234u);
}

static void test_stepper_preload_lifecycle(void) {
    stepper_setup();
    MotorStepper_SetVelocity(8.0f);
    MotorStepper_SetVelocity(12.0f);
    irq_fire(); /* ISR写入12步/s，但硬件本周期实际仍为8步/s */
    g_tim_regs.EGR = 0; g_tim_regs.CNT = 987u;
    MotorStepper_SetVelocity(20.0f); /* 相对实际8步/s超过2倍，相对预装载12步/s未超过 */
    CHECK((g_tim_regs.EGR & TIM_EGR_UG) != 0u && g_tim_regs.CNT == 0u);
    CHECK(MotorStepper_GetSteps() == 1u);

    stepper_setup();
    MotorStepper_SetVelocity(1000.0f);
    uint64_t fast_ticks = timer_register_ticks();
    MotorStepper_SetVelocity(0.01f);
    irq_fire(); /* 极低速已预装载，下一次事件将生效 */
    g_tim_regs.EGR = 0; g_tim_regs.CNT = 456u;
    MotorStepper_SetVelocity(1000.0f); /* 撤销即将生效的50秒旧周期 */
    CHECK((g_tim_regs.EGR & TIM_EGR_UG) != 0u && g_tim_regs.CNT == 0u);
    CHECK(timer_register_ticks() == fast_ticks);
    CHECK(MotorStepper_GetSteps() == 1u);
    irq_fire(); CHECK(MotorStepper_GetSteps() == 1u); /* 补低电平，无额外脉冲 */

    stepper_setup();
    MotorStepper_SetVelocity(8.0f); MotorStepper_SetVelocity(12.0f);
    irq_fire();
    g_tim_regs.EGR = 0; g_tim_regs.CNT = 333u;
    for (unsigned i = 0; i < 20; i++) MotorStepper_SetVelocity(12.0f);
    CHECK(g_tim_regs.CNT == 333u && g_tim_regs.EGR == 0u); /* 相同预装载请求不饿死计数器 */
    irq_fire(); /* 12步/s现已真实生效 */
    g_tim_regs.EGR = 0; g_tim_regs.CNT = 444u;
    MotorStepper_SetVelocity(20.0f); /* 相对当前12步/s不足2倍，不能误用旧8步/s */
    CHECK(g_tim_regs.CNT == 444u && g_tim_regs.EGR == 0u);

    MotorStepper_Stop();
    CHECK(!MotorStepper_IsRunning());
    CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET);
    MotorStepper_SetVelocity(1000.0f); irq_fire();
    g_tim_regs.EGR = 0; g_tim_regs.CNT = 555u;
    MotorStepper_SetVelocity(1000.0f);
    CHECK(g_tim_regs.EGR == 0u && g_tim_regs.CNT == 555u); /* STOP清除旧预装载历史 */

    MotorStepper_SetVelocity(0.01f); irq_fire();
    MotorStepper_SetVelocity(-1000.0f); /* 换向不得继承旧预装载 */
    CHECK(g_motor.dir == TMC2209_DIR_CW);
    CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET);
    irq_fire();
    g_tim_regs.EGR = 0; g_tim_regs.CNT = 666u;
    MotorStepper_SetVelocity(-1000.0f);
    CHECK(g_tim_regs.EGR == 0u && g_tim_regs.CNT == 666u);
}

static void test_stepper_final_pulse_and_target_clear(void) {
    stepper_setup();
    MotorStepper_MoveSteps(2, 1000.0f);
    CHECK(MotorStepper_IsRunning());

    irq_fire();   /* 上升沿 1 */
    CHECK(MotorStepper_GetSteps() == 1);
    CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET);
    irq_fire();   /* 下降沿 */
    CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET);
    irq_fire();   /* 上升沿 2, 到目标 */
    CHECK(MotorStepper_GetSteps() == 2);
    CHECK(MotorStepper_IsRunning());   /* 必须等低电平收尾 */
    CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET);
    irq_fire();   /* 下降沿后停表 */
    CHECK(!MotorStepper_IsRunning());
    CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET);

    /* 有限步数 → 连续速度: 旧目标必须清除 */
    stepper_setup();
    MotorStepper_MoveSteps(1, 1000.0f);
    MotorStepper_SetVelocity(1000.0f);
    irq_fire();   /* 上升沿达到 old target 位置 */
    irq_fire();   /* 下降沿 */
    CHECK(MotorStepper_IsRunning());
    CHECK(MotorStepper_GetSteps() == 1);
    MotorStepper_Stop();

    /* 末步上升沿后、低电平收尾前收到连续速度命令: 不得停表或丢步 */
    stepper_setup();
    MotorStepper_MoveSteps(1, 1000.0f);
    irq_fire();                       /* 上升沿, 已到目标, 等收尾 */
    CHECK(MotorStepper_IsRunning());
    MotorStepper_SetVelocity(1000.0f);/* 切换连续速度, 清除 finish */
    irq_fire();                       /* 下降沿 */
    CHECK(MotorStepper_IsRunning());
    CHECK(MotorStepper_GetSteps() == 1);
    CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET);
    MotorStepper_Stop();
}

static void test_stepper_direction_cache(void) {
    stepper_setup();

    /* 模拟外部/串口直接改了硬件 DIR, stepper 不能沿用旧缓存 */
    TMC2209_SetDirection(&g_motor, TMC2209_DIR_CW);
    MotorStepper_SetVelocity(1000.0f);    /* 期望 CCW */
    CHECK(g_motor.dir == TMC2209_DIR_CCW);
    CHECK(MotorStepper_IsRunning());

    /* 运动中的安全改向: 先停表并拉低 STEP */
    MotorStepper_SetDirection(TMC2209_DIR_CW);
    CHECK(!MotorStepper_IsRunning());
    CHECK(g_motor.dir == TMC2209_DIR_CW);
    CHECK(stub_gpio_last(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET);

    MotorStepper_SetVelocity(mk_nan());
    CHECK(!MotorStepper_IsRunning());
}

/* ========================================================================= */
/*  MT6701                                                                    */
/* ========================================================================= */
static void test_mt6701_uninit_health(void) {
    MT6701_Sample s;
    uint8_t hs;

    stub_reset();
    stub_i2c.device_ready = 0;
    (void)MT6701_ReadRaw();
    CHECK(MT6701_GetErrorCount() >= 1);       /* 未初始化读失败必须计数 */
    CHECK(MT6701_ReadSample(&s) == 0);
    CHECK(s.valid == 0);
    CHECK(s.initialized == 0);

    hs = MT6701_CheckHealth();
    CHECK(hs == 2);                           /* 无器件 */

    stub_advance_tick(2000);
    stub_i2c.device_ready = 1;
    stub_i2c.raw = 1234;
    hs = MT6701_CheckHealth();
    CHECK(hs == 0);                           /* 重试成功不能返回 1(锁死) */
    CHECK(MT6701_IsHealthy() == 1);

    CHECK(MT6701_SetZeroPosition() == -3);    /* 无手册依据: 明确不支持 */
}

static void test_mt6701_samples(void) {
    MT6701_Sample s;

    stub_i2c.device_ready = 1;
    stub_i2c.mem_read_fail = 0;

    MT6701_ResetTurns();
    stub_set_tick(10000);
    stub_i2c.raw = 16370;                     /* ~359.7° */
    CHECK(MT6701_ReadSample(&s) == 1);
    CHECK(s.valid == 1 && s.turns == 0);

    stub_advance_tick(5);
    stub_i2c.raw = 5;                         /* 正向跨 360° → 0° */
    CHECK(MT6701_ReadSample(&s) == 1);
    CHECK(s.turns == 1);
    CHECK_NEAR(s.continuous_deg, 360.11f, 0.1f);

    stub_advance_tick(5);
    stub_i2c.raw = 16370;                     /* 反向回绕 */
    CHECK(MT6701_ReadSample(&s) == 1);
    CHECK(s.turns == 0);

    /* 读失败: 样本无效且不更新圈数 */
    stub_advance_tick(5);
    stub_i2c.mem_read_fail = 1;
    CHECK(MT6701_ReadSample(&s) == 0);
    CHECK(s.valid == 0);
    CHECK(s.turns == 0);

    /* 恢复 ACK 后仍需真实角度读成功 */
    stub_i2c.mem_read_fail = 0;
    stub_advance_tick(5);
    stub_i2c.raw = 100;
    CHECK(MT6701_ReadSample(&s) == 1);

    /* 长间隔: 多圈失效并锁存, 正常样本不能自动恢复可信 */
    {
        int32_t turns_before_gap = MT6701_GetTurns();
        stub_advance_tick(MT6701_TURN_GAP_MS + 50u);
        stub_i2c.raw = 200;
        CHECK(MT6701_ReadSample(&s) == 1);
        CHECK(s.turns_trusted == 0);
        stub_advance_tick(5);
        stub_i2c.raw = 210;
        CHECK(MT6701_ReadSample(&s) == 1);
        CHECK(s.turns_trusted == 0);
        CHECK(s.turns == turns_before_gap);   /* 锁存期间不猜圈数 */
    }

    /* 显式重建参考后才恢复可信 */
    CHECK(MT6701_ReestablishTurns(0) == 0);
    stub_advance_tick(5);
    stub_i2c.raw = 220;
    CHECK(MT6701_ReadSample(&s) == 1);
    CHECK(s.turns_trusted == 1);

    /* 时间戳必须是读取完成时刻, 不能取阻塞前 now */
    {
        uint32_t t0 = stub_get_tick();
        stub_i2c.read_delay_ms = 20;
        stub_advance_tick(5);
        t0 = stub_get_tick();
        CHECK(MT6701_ReadSample(&s) == 1);
        CHECK(s.tick_ms >= t0 + 20u);
        stub_i2c.read_delay_ms = 0;
    }
}

/* ========================================================================= */
/*  Feedback scheduler                                                        */
/* ========================================================================= */
static void make_sample(MT6701_Sample *s, uint8_t valid, uint32_t tick,
                        float angle, int32_t turns, uint8_t trusted) {
    memset(s, 0, sizeof(*s));
    s->valid = valid;
    s->initialized = 1;
    s->tick_ms = tick;
    s->angle_deg = angle;
    s->turns = turns;
    s->continuous_deg = angle + (float)turns * 360.0f;
    s->turns_trusted = trusted;
}

static void test_feedback_scheduler(void) {
    MotorFeedback f;
    MotorFeedbackResult r;
    MT6701_Sample s;

    MotorFeedback_Reset(&f);

    make_sample(&s, 1, 1000, 10.0f, 0, 1);
    MotorFeedback_Process(&f, &s, MOTOR_PID_WRAP, 0.005f, &r);
    CHECK(r.usable == 1);
    CHECK_NEAR(r.dt, 0.005f, 1e-6f);

    /* 短失败: 恢复后的 dt 覆盖相邻有效样本间隔 */
    make_sample(&s, 0, 1010, 10.0f, 0, 1);
    MotorFeedback_Process(&f, &s, MOTOR_PID_WRAP, 0.005f, &r);
    CHECK(r.usable == 0);
    make_sample(&s, 1, 1020, 11.0f, 0, 1);
    MotorFeedback_Process(&f, &s, MOTOR_PID_WRAP, 0.005f, &r);
    CHECK(r.usable == 1);
    CHECK_NEAR(r.dt, 0.020f, 1e-6f);

    /* 长间隔: 不可用; 后续正常样本可重新计时, 但 MT6701 坐标锁存仍独立 */
    make_sample(&s, 1, 2000, 20.0f, 0, 1);
    MotorFeedback_Process(&f, &s, MOTOR_PID_WRAP, 0.005f, &r);
    make_sample(&s, 1, 2000 + MT6701_TURN_GAP_MS + 1u, 30.0f, 0, 1);
    MotorFeedback_Process(&f, &s, MOTOR_PID_WRAP, 0.005f, &r);
    CHECK(r.usable == 0);
    CHECK(r.long_gap == 1);

    /* CONT 下圈数不可信: 即使原始样本有效也不可用于闭环 */
    make_sample(&s, 1, 3000, 40.0f, 0, 0);
    MotorFeedback_Process(&f, &s, MOTOR_PID_CONT, 0.005f, &r);
    CHECK(r.raw_valid == 1);
    CHECK(r.coordinate_bad == 1);
    CHECK(r.usable == 0);

    /* 同一 raw 样本在 WRAP 模式只依赖圈内角 */
    MotorFeedback_Process(&f, &s, MOTOR_PID_WRAP, 0.005f, &r);
    CHECK(r.usable == 1);
}

/* ========================================================================= */
/*  MotorCAN gates / params                                                   */
/* ========================================================================= */
#define NODE 4u

static MotorPID g_pid_test;

static void can_setup(void) {
    MT6701_Sample s;
    TMC2209_PinConfig cfg = {
        { GPIOA, GPIO_PIN_0 },
        { GPIOA, GPIO_PIN_5 },
        { GPIOA, GPIO_PIN_6 },
        { GPIOA, GPIO_PIN_7 },
        { GPIOA, GPIO_PIN_8 },
    };

    stub_can_clear();
    stub_i2c.device_ready = 1;
    stub_i2c.mem_read_fail = 0;
    stub_i2c.raw = 0;
    stub_i2c.read_delay_ms = 0;
    (void)MT6701_Init();                 /* 清错误计数并保证已初始化 */
    (void)MT6701_ReadSample(&s);

    memset(&g_tim_regs, 0, sizeof(g_tim_regs));
    TMC2209_Init(&g_motor, &cfg);
    MotorStepper_Init(&g_motor, &g_htim);
    MotorPID_Init(&g_pid_test);
    MotorCAN_Init(&g_motor, &g_pid_test, NODE);
    stub_can_clear();
}

static void can_task(void) { MotorCAN_Task(); }

static void send_sdo_write(uint8_t cmd, uint16_t idx, uint8_t sub, uint32_t val) {
    uint8_t d[8];
    d[0] = cmd;
    d[1] = (uint8_t)(idx & 0xFFu);
    d[2] = (uint8_t)(idx >> 8);
    d[3] = sub;
    d[4] = (uint8_t)(val & 0xFFu);
    d[5] = (uint8_t)((val >> 8) & 0xFFu);
    d[6] = (uint8_t)((val >> 16) & 0xFFu);
    d[7] = (uint8_t)((val >> 24) & 0xFFu);
    stub_can_push(0x600u | NODE, d, 8);
}
static void send_sdo_write_f32(uint16_t idx, float f) {
    uint32_t u;
    memcpy(&u, &f, 4);
    send_sdo_write(MCAN_SDO_WRITE_4, idx, 0, u);
}
static void send_rpdo1(uint8_t cmd, int32_t val) {
    uint8_t d[8] = {0};
    d[0] = cmd;
    d[1] = (uint8_t)(val & 0xFF);
    d[2] = (uint8_t)((val >> 8) & 0xFF);
    d[3] = (uint8_t)((val >> 16) & 0xFF);
    d[4] = (uint8_t)((val >> 24) & 0xFF);
    stub_can_push(0x200u | NODE, d, 8);
}
static void send_nmt(uint8_t cmd) {
    uint8_t d[2] = { cmd, (uint8_t)NODE };
    stub_can_push(0x000u, d, 2);
}
static const CAN_Frame *last_sdo_tx(void) {
    return stub_can_tx_last_id(0x580u | NODE);
}
static uint32_t tx_u32_at4(void) {
    const CAN_Frame *f = last_sdo_tx();
    if (!f) return 0;
    return (uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8) |
           ((uint32_t)f->data[6] << 16) | ((uint32_t)f->data[7] << 24);
}
static int last_tx_is_abort(void) {
    const CAN_Frame *f = last_sdo_tx();
    return f && f->data[0] == MCAN_SDO_ABORT;
}
static int last_tx_is_ack(void) {
    const CAN_Frame *f = last_sdo_tx();
    return f && f->data[0] == MCAN_SDO_WRITE_ACK;
}

static void test_can_start_gates(void) {
    can_setup();

    /* 驱动未使能: SDO 目标不得自动启动 */
    send_sdo_write(MCAN_SDO_WRITE_4, MCAN_OD_TARGET_ANGLE, 0, 10000);
    can_task();
    CHECK(last_tx_is_abort());
    CHECK(tx_u32_at4() == MCAN_ABORT_STATE);
    CHECK(g_pid_test.enabled == 0);
    CHECK(g_motor.enabled == 0);

    /* RPDO 目标也不得自动使能 */
    send_rpdo1(MCAN_CMD_SET_ANGLE, 20000);
    can_task();
    CHECK(g_pid_test.enabled == 0);
    CHECK(g_motor.enabled == 0);

    /* 显式 ENABLE 才能使能, 之后 SDO 目标接受 */
    send_rpdo1(MCAN_CMD_ENABLE, 0);
    can_task();
    CHECK(g_motor.enabled == 1);
    CHECK(g_pid_test.enabled == 1);

    send_sdo_write(MCAN_SDO_WRITE_4, MCAN_OD_TARGET_ANGLE, 0, 10000);
    can_task();
    CHECK(last_tx_is_ack());
    CHECK_NEAR(g_pid_test.target, 10.0f, 0.001f);

    /* PREOP 不得被 RPDO 绕过 */
    send_nmt(MCAN_NMT_PREOP);
    can_task();
    CHECK(g_pid_test.enabled == 0);
    send_rpdo1(MCAN_CMD_SET_ANGLE, 30000);
    can_task();
    CHECK(g_pid_test.enabled == 0);

    /* 故障锁存: 新运动被拒绝 */
    send_nmt(MCAN_NMT_START);
    can_task();
    MotorCAN_RaiseFault(MCAN_FAULT_ENC_DATA, MCAN_FR_ENC_DATA);
    CHECK(g_pid_test.enabled == 0);
    send_rpdo1(MCAN_CMD_SET_ANGLE, 40000);
    can_task();
    CHECK(g_pid_test.enabled == 0);
    send_sdo_write(MCAN_SDO_WRITE_4, MCAN_OD_TARGET_ANGLE, 0, 50000);
    can_task();
    CHECK(last_tx_is_abort());

    /* NMT START 不得清锁存; STOP 后 START 也不得使能驱动 */
    send_nmt(MCAN_NMT_STOP);
    can_task();
    CHECK(g_motor.enabled == 0);
    send_nmt(MCAN_NMT_START);
    can_task();
    CHECK(g_motor.enabled == 0);

    /* NMT Reset 只清软件锁存, 驱动仍失能 */
    send_nmt(MCAN_NMT_RESET_NODE);
    can_task();
    CHECK(MotorCAN_GetInfo()->fault_reg == 0);
    CHECK(g_motor.enabled == 0);

    /* 软件锁存清除但真实反馈无效: ENABLE 仍不得启动闭环 */
    stub_i2c.mem_read_fail = 1;
    (void)MT6701_ReadSample(&(MT6701_Sample){0});
    (void)MT6701_ReadSample(&(MT6701_Sample){0});
    (void)MT6701_ReadSample(&(MT6701_Sample){0});
    send_nmt(MCAN_NMT_START);          /* 网络启动本身不是闭环启动 */
    can_task();
    TMC2209_Disable(&g_motor);         /* 模拟驱动处于失能状态 */
    send_rpdo1(MCAN_CMD_ENABLE, 0);
    can_task();
    CHECK(g_motor.enabled == 0);       /* 反馈无效: 不得启动闭环/使能 */
    stub_i2c.mem_read_fail = 0;
    (void)MT6701_ReadSample(&(MT6701_Sample){0});
    CHECK(MT6701_IsHealthy() == 1);
}

static void test_can_group_gate(void) {
    uint8_t d[4];
    can_setup();

    send_sdo_write(MCAN_SDO_WRITE_1, MCAN_OD_GROUP_ID, 0, 1);
    can_task();
    CHECK(MotorCAN_GetGroupId() == 1);

    /* 显式使能后组 STOP 锁存 */
    send_rpdo1(MCAN_CMD_ENABLE, 0);
    can_task();
    CHECK(g_motor.enabled == 1);

    d[0] = 1; d[1] = 1; d[2] = 0; d[3] = MCAN_SYNC_GROUP_STOP;
    stub_can_push(0x080u, d, 4);
    can_task();
    CHECK((MotorCAN_GetGroupStatus() & 0x02u) != 0);
    CHECK(g_pid_test.enabled == 0);

    send_sdo_write(MCAN_SDO_WRITE_4, MCAN_OD_TARGET_ANGLE, 0, 10000);
    can_task();
    CHECK(last_tx_is_abort());

    send_nmt(MCAN_NMT_RESET_NODE);
    can_task();
    CHECK((MotorCAN_GetGroupStatus() & 0x02u) == 0);
}

static void test_can_param_validation(void) {
    float old_kp, old_accel, old_min, old_max;
    can_setup();

    old_kp = g_pid_test.kp;
    send_sdo_write_f32(MCAN_OD_PID_KP, mk_nan());
    can_task();
    CHECK(last_tx_is_abort());
    CHECK(g_pid_test.kp == old_kp);

    old_accel = g_pid_test.max_accel;
    send_sdo_write_f32(MCAN_OD_MAX_ACCEL, 0.0f);
    can_task();
    CHECK(last_tx_is_abort());
    CHECK(g_pid_test.max_accel == old_accel);

    /* deadband_exit 必须 > deadband_enter */
    send_sdo_write_f32(MCAN_OD_DEADBAND_IN, 0.05f);
    can_task();
    CHECK(last_tx_is_ack());
    send_sdo_write_f32(MCAN_OD_DEADBAND_OUT, 0.01f);
    can_task();
    CHECK(last_tx_is_abort());

    /* 非法软限位区间必须拒绝且不覆盖旧值 */
    old_min = g_pid_test.soft_min;
    old_max = g_pid_test.soft_max;
    send_sdo_write(MCAN_SDO_WRITE_4, MCAN_OD_SOFT_MIN, 0, 1000);
    can_task();
    CHECK(last_tx_is_ack());
    send_sdo_write(MCAN_SDO_WRITE_4, MCAN_OD_SOFT_MAX, 0, 500);
    can_task();
    CHECK(last_tx_is_abort());
    CHECK(g_pid_test.soft_max == old_max);
    CHECK(g_pid_test.soft_min == 1.0f);
    (void)old_min;
}

static void test_can_mode_switch_no_jump(void) {
    can_setup();

    send_rpdo1(MCAN_CMD_ENABLE, 0);
    can_task();
    CHECK(g_motor.enabled == 1);

    /* 切 CONT: 用最后有效样本立即重基准, 不能留下未同步坐标 */
    send_sdo_write(MCAN_SDO_WRITE_1, MCAN_OD_POS_MODE, 0, MCAN_POSMODE_CONT);
    can_task();
    CHECK(g_pid_test.pos_mode == MOTOR_PID_CONT);
    CHECK(g_pid_test.coord_dirty == 0);

    /* 紧接着下发多圈目标应被接受 (不应被后续重基准覆盖) */
    send_sdo_write(MCAN_SDO_WRITE_4, MCAN_OD_TARGET_ANGLE, 0, 720000);
    can_task();
    CHECK(last_tx_is_ack());
    CHECK_NEAR(g_pid_test.target, 720.0f, 0.001f);

    /* 重复写同一模式不得把当前目标重基准掉 */
    send_sdo_write(MCAN_SDO_WRITE_1, MCAN_OD_POS_MODE, 0, MCAN_POSMODE_CONT);
    can_task();
    CHECK(last_tx_is_ack());
    CHECK_NEAR(g_pid_test.target, 720.0f, 0.001f);
}

static void test_can_coordinate_latch_recovery(void) {
    MT6701_Sample s;
    can_setup();

    send_rpdo1(MCAN_CMD_ENABLE, 0);
    can_task();
    CHECK(g_motor.enabled == 1);

    send_sdo_write(MCAN_SDO_WRITE_1, MCAN_OD_POS_MODE, 0, MCAN_POSMODE_CONT);
    can_task();
    CHECK(g_pid_test.pos_mode == MOTOR_PID_CONT);

    /* 制造长间隔: CONT 多圈坐标锁存失效 */
    stub_advance_tick(MT6701_TURN_GAP_MS + 10u);
    stub_i2c.raw = 300;
    CHECK(MT6701_ReadSample(&s) == 1);
    CHECK(s.turns_trusted == 0);

    /* 坐标失效时目标命令必须被拒绝 (即使错误计数为 0) */
    CHECK(MotorCAN_GetControlFeedback(&(float){0}) == 0);
    CHECK(MotorCAN_IsClosedLoopAllowed() == 0);
    send_sdo_write(MCAN_SDO_WRITE_4, MCAN_OD_TARGET_ANGLE, 0, 720000);
    can_task();
    CHECK(last_tx_is_abort());
    CHECK(tx_u32_at4() == MCAN_ABORT_STATE);

    /* 显式重建多圈坐标后才允许新目标 */
    send_sdo_write(MCAN_SDO_WRITE_1, MCAN_OD_MULTITURN_RESET, 0, 1);
    can_task();
    CHECK(last_tx_is_ack());
    send_sdo_write(MCAN_SDO_WRITE_4, MCAN_OD_TARGET_ANGLE, 0, 720000);
    can_task();
    CHECK(last_tx_is_ack());
    CHECK_NEAR(g_pid_test.target, 720.0f, 0.001f);
}

static void send_sync_frame(uint8_t group, uint16_t seq, uint8_t action) {
    uint8_t d[4];
    d[0] = group;
    d[1] = (uint8_t)(seq & 0xFFu);
    d[2] = (uint8_t)(seq >> 8);
    d[3] = action;
    stub_can_push(0x080u, d, 4);
}
static uint8_t last_ack_status(void) {
    const CAN_Frame *f = stub_can_tx_last_id(0x380u | NODE);
    return f ? f->data[3] : 0xFFu;
}

static void test_can_ptp_link_timeout_report_only(void) {
    can_setup();
    send_rpdo1(MCAN_CMD_ENABLE, 0);
    can_task();
    CHECK(g_pid_test.enabled == 1);
    send_sdo_write(MCAN_SDO_WRITE_1, MCAN_OD_CMD_MODE, 0, MCAN_CMDMODE_PTP);
    can_task();
    CHECK(g_pid_test.enabled == 1);

    stub_advance_tick(1500);           /* link timeout > 1000, 未分组 PTP */
    can_task();
    CHECK(g_pid_test.enabled == 1);    /* 只报告, 不停机 */
    CHECK(MotorCAN_GetInfo()->fault_code == MCAN_FAULT_CAN_TIMEOUT);
}

static void test_can_wrong_group_sync_not_feed(void) {
    can_setup();
    send_sdo_write(MCAN_SDO_WRITE_1, MCAN_OD_GROUP_ID, 0, 1);
    can_task();
    CHECK(MotorCAN_GetGroupId() == 1);

    stub_advance_tick(100);            /* > group_ref_to(50), < link(1000) */
    send_sync_frame(2, 1, MCAN_SYNC_COMMIT);   /* 错误组 */
    can_task();
    CHECK(MotorCAN_GetInfo()->fault_code == MCAN_FAULT_CAN_TIMEOUT);
}

static void test_can_expired_commit_and_old_seq(void) {
    MT6701_Sample s;

    can_setup();
    send_sdo_write(MCAN_SDO_WRITE_1, MCAN_OD_GROUP_ID, 0, 1);
    can_task();
    send_rpdo1(MCAN_CMD_ENABLE, 0);
    can_task();
    CHECK(g_pid_test.enabled == 1);

    /* 预装载 seq=7, 故意等到过期再 COMMIT */
    {
        uint8_t d[8] = {0};
        d[0] = MCAN_CMD_SET_ANGLE;
        d[1] = 0; d[2] = 0; d[3] = 0; d[4] = 0;
        d[5] = 7; d[6] = 0; d[7] = MCAN_FLAG_STAGE_SYNC;
        stub_can_push(0x200u | NODE, d, 8);
        can_task();
        CHECK(last_ack_status() == MCAN_ACK_READY);
    }
    stub_advance_tick(200);
    stub_i2c.raw = 0;
    CHECK(MT6701_ReadSample(&s) == 1);  /* 刷新控制样本, 排除反馈门禁干扰 */
    send_sync_frame(1, 7, MCAN_SYNC_COMMIT);
    can_task();
    CHECK(last_ack_status() == MCAN_ACK_REJECTED);

    /* 正常提交 seq=8, 之后旧序号 7 必须拒绝 */
    {
        uint8_t d[8] = {0};
        d[0] = MCAN_CMD_SET_ANGLE;
        d[5] = 8; d[7] = MCAN_FLAG_STAGE_SYNC;
        stub_can_push(0x200u | NODE, d, 8);
        can_task();
        CHECK(last_ack_status() == MCAN_ACK_READY);
    }
    send_sync_frame(1, 8, MCAN_SYNC_COMMIT);
    can_task();
    CHECK(last_ack_status() == MCAN_ACK_COMMITTED);

    {
        uint8_t d[8] = {0};
        d[0] = MCAN_CMD_SET_ANGLE;
        d[5] = 7; d[7] = MCAN_FLAG_STAGE_SYNC;
        stub_can_push(0x200u | NODE, d, 8);
        can_task();
        CHECK(last_ack_status() == MCAN_ACK_REJECTED);
    }

    /* 16bit 回绕: 以接近边界的已提交序号为基线, 0xFFFF → 0x0000 应接受 */
    {
        uint8_t d[8] = {0};

        MotorCAN_TestSetCommitSeq(0xFFFEu, 1u);
        d[0] = MCAN_CMD_SET_ANGLE;
        d[5] = 0xFF; d[6] = 0xFF; d[7] = MCAN_FLAG_STAGE_SYNC;
        stub_can_push(0x200u | NODE, d, 8);
        can_task();
        CHECK(last_ack_status() == MCAN_ACK_READY);
        send_sync_frame(1, 0xFFFF, MCAN_SYNC_COMMIT);
        can_task();
        CHECK(last_ack_status() == MCAN_ACK_COMMITTED);

        d[5] = 0x00; d[6] = 0x00;
        stub_can_push(0x200u | NODE, d, 8);
        can_task();
        CHECK(last_ack_status() == MCAN_ACK_READY);
        send_sync_frame(1, 0x0000, MCAN_SYNC_COMMIT);
        can_task();
        CHECK(last_ack_status() == MCAN_ACK_COMMITTED);

        /* 回绕后旧序号 0xFFFF 必须拒绝 */
        d[5] = 0xFF; d[6] = 0xFF;
        stub_can_push(0x200u | NODE, d, 8);
        can_task();
        CHECK(last_ack_status() == MCAN_ACK_REJECTED);
    }
}

static void test_can_abort_matches_transaction(void) {
    can_setup();
    send_sdo_write(MCAN_SDO_WRITE_1, MCAN_OD_GROUP_ID, 0, 1);
    can_task();
    send_rpdo1(MCAN_CMD_ENABLE, 0);
    can_task();
    CHECK(g_pid_test.enabled == 1);

    {
        uint8_t d[8] = {0};
        d[0] = MCAN_CMD_SET_ANGLE;
        d[5] = 9; d[7] = MCAN_FLAG_STAGE_SYNC;
        stub_can_push(0x200u | NODE, d, 8);
        can_task();
        CHECK(last_ack_status() == MCAN_ACK_READY);
    }
    /* 旧 seq 的 ABORT 不得取消新的 pending */
    send_sync_frame(1, 8, MCAN_SYNC_ABORT_PENDING);
    can_task();
    CHECK(last_ack_status() == MCAN_ACK_STOPPED);

    send_sync_frame(1, 9, MCAN_SYNC_COMMIT);
    can_task();
    CHECK(last_ack_status() == MCAN_ACK_COMMITTED);
}

static void test_can_short_frame_ignored(void) {
    uint8_t d[4];
    can_setup();
    d[0] = MCAN_CMD_SET_ANGLE;
    d[1] = 0x10; d[2] = 0x27; d[3] = 0;
    stub_can_push(0x200u | NODE, d, 4);
    can_task();
    CHECK(g_pid_test.enabled == 0);
    CHECK_NEAR(g_pid_test.target, 0.0f, 0.001f);
}

static void test_can_local_fault_stops_motion_immediately(void) {
    can_setup();
    send_rpdo1(MCAN_CMD_ENABLE, 0);
    can_task();
    CHECK(g_pid_test.enabled == 1);
    CHECK(g_motor.enabled == 1);

    /* 制造实际运动: STEP 定时器正在运行 */
    MotorStepper_MoveSteps(1000, 500.0f);
    CHECK(MotorStepper_IsRunning());

    MotorCAN_RaiseFault(MCAN_FAULT_ENC_DATA, MCAN_FR_ENC_DATA);
    CHECK(g_pid_test.enabled == 0);          /* 立即停 PID */
    CHECK(!MotorStepper_IsRunning());        /* 立即停 STEP */
    CHECK(MotorCAN_IsMotionAllowed() == 0);
    CHECK(MotorCAN_GetInfo()->fault_code == MCAN_FAULT_ENC_DATA);

    /* 锁存后新运动命令不得重新启动 */
    send_rpdo1(MCAN_CMD_SET_ANGLE, 20000);
    can_task();
    CHECK(g_pid_test.enabled == 0);
    CHECK(!MotorStepper_IsRunning());

    /* POS_ERR 同样立即停机 */
    can_setup();
    send_rpdo1(MCAN_CMD_ENABLE, 0);
    can_task();
    CHECK(g_pid_test.enabled == 1);
    MotorStepper_MoveSteps(1000, 500.0f);
    CHECK(MotorStepper_IsRunning());
    MotorCAN_RaiseFault(MCAN_FAULT_POS_ERR, MCAN_FR_POS_ERR);
    CHECK(g_pid_test.enabled == 0);
    CHECK(!MotorStepper_IsRunning());
    CHECK(MotorCAN_IsMotionAllowed() == 0);
}

static void test_can_open_loop_gate(void) {
    can_setup();

    /* 驱动未使能: SET_VEL 不启动 */
    send_rpdo1(MCAN_CMD_SET_VEL, 500000);
    can_task();
    CHECK(!MotorStepper_IsRunning());

    send_rpdo1(MCAN_CMD_ENABLE, 0);
    can_task();
    CHECK(g_motor.enabled == 1);

    send_rpdo1(MCAN_CMD_SET_VEL, 500000);   /* 500 °/s */
    can_task();
    CHECK(MotorStepper_IsRunning());

    send_nmt(MCAN_NMT_PREOP);
    can_task();
    CHECK(!MotorStepper_IsRunning());
}

static void send_compact(uint8_t cmd, int32_t value, uint16_t seq, uint8_t flags) {
    uint8_t d[8] = {0};
    d[0] = cmd;
    d[1] = (uint8_t)value;
    d[2] = (uint8_t)(value >> 8);
    d[3] = (uint8_t)(value >> 16);
    d[4] = (uint8_t)(value >> 24);
    d[5] = (uint8_t)seq;
    d[6] = (uint8_t)(seq >> 8);
    d[7] = flags;
    stub_can_push(0x200u | NODE, d, 8);
    can_task();
}

static void test_compact_move_speed_and_replay(void) {
    can_setup();
    CHECK(g_motor.enabled == 0);
    send_compact(MCAN_CMD_MOVE, 90000, 7, 0);
    CHECK(last_ack_status() == MCAN_ACK_COMMITTED);
    CHECK(g_motor.enabled && g_pid_test.enabled);
    CHECK_NEAR(g_pid_test.target, 90.0f, 0.001f);
    g_pid_test.integral = 4;
    g_pid_test.vel_ref = 100;
    send_compact(MCAN_CMD_MOVE, 90000, 7, 0);
    CHECK_NEAR(g_pid_test.integral, 4, 0.001f);
    CHECK_NEAR(g_pid_test.vel_ref, 100, 0.001f);
    send_compact(MCAN_CMD_MOVE, 180000, 7, 0);
    CHECK(last_ack_status() == MCAN_ACK_REJECTED);
    CHECK_NEAR(g_pid_test.target, 90, 0.001f);
    send_compact(MCAN_CMD_SPEED, 50000, 7, 0);
    CHECK(last_ack_status() == MCAN_ACK_RUNNING);
    CHECK_NEAR(g_pid_test.max_speed, 50, 0.001f);
    CHECK_NEAR(g_pid_test.integral, 4, 0.001f);
    CHECK_NEAR(g_pid_test.vel_ref, 100, 0.001f);
    g_pid_test.max_accel = 1000.0f;
    MotorPID_Update(&g_pid_test, 0, 0.005f);
    CHECK(g_pid_test.vel_ref < 100 && g_pid_test.vel_ref > 50);
    send_compact(MCAN_CMD_SPEED, 20000, 6, 0);
    CHECK(last_ack_status() == MCAN_ACK_REJECTED);
    CHECK_NEAR(g_pid_test.max_speed, 50, 0.001f);
    send_rpdo1(MCAN_CMD_DISABLE, 0);
    can_task();
    send_compact(MCAN_CMD_MOVE, 90000, 7, 0);
    CHECK(last_ack_status() == MCAN_ACK_REJECTED);
    CHECK(!g_pid_test.enabled && !g_motor.enabled);
    send_compact(MCAN_CMD_MOVE, 45000, 8, 0);
    CHECK(last_ack_status() == MCAN_ACK_COMMITTED);
}

static void test_compact_group_stop_invalidates_stage(void) {
    can_setup();
    send_sdo_write(MCAN_SDO_WRITE_1, MCAN_OD_GROUP_ID, 0, 1);
    can_task();
    send_compact(MCAN_CMD_MOVE, 90000, 10, MCAN_FLAG_STAGE_SYNC);
    CHECK(last_ack_status() == MCAN_ACK_READY);
    CHECK(!g_motor.enabled && !g_pid_test.enabled);
    send_nmt(MCAN_NMT_STOP);
    can_task();
    CHECK((MotorCAN_GetGroupStatus() & 1u) == 0);
    send_nmt(MCAN_NMT_START);
    can_task();
    send_sync_frame(1, 10, MCAN_SYNC_COMMIT);
    can_task();
    CHECK(last_ack_status() == MCAN_ACK_REJECTED);
    CHECK(!g_pid_test.enabled);
    send_compact(MCAN_CMD_MOVE, 90000, 10, MCAN_FLAG_STAGE_SYNC);
    CHECK(last_ack_status() == MCAN_ACK_REJECTED);
    send_compact(MCAN_CMD_MOVE, 90000, 11, MCAN_FLAG_STAGE_SYNC);
    CHECK(last_ack_status() == MCAN_ACK_READY);
    send_sync_frame(1, 11, MCAN_SYNC_COMMIT);
    can_task();
    CHECK(last_ack_status() == MCAN_ACK_COMMITTED);
    CHECK(g_pid_test.enabled && g_motor.enabled);
    CHECK_NEAR(g_pid_test.target, 90, 0.001f);
    send_compact(MCAN_CMD_MOVE, 180000, 11, MCAN_FLAG_STAGE_SYNC);
    CHECK(last_ack_status() == MCAN_ACK_REJECTED);
    CHECK_NEAR(g_pid_test.target, 90, 0.001f);
    send_compact(MCAN_CMD_MOVE, 90000, 11, MCAN_FLAG_STAGE_SYNC);
    CHECK(last_ack_status() == MCAN_ACK_COMMITTED);
    g_pid_test.state = MOTOR_PID_HOLDING;
    can_task();
    send_compact(MCAN_CMD_MOVE, 45000, 50, 0);
    CHECK(last_ack_status() == MCAN_ACK_COMMITTED);
    send_sync_frame(1, 11, MCAN_SYNC_COMMIT);
    can_task();
    CHECK(last_ack_status() == MCAN_ACK_REJECTED);
    CHECK_NEAR(g_pid_test.target, 45, 0.001f);
}

static void test_compact_broadcast_feed_done_and_timeout(void) {
    MT6701_Sample sample;
    can_setup();
    send_compact(MCAN_CMD_MOVE, 90000, 0xFFFF, 0);
    CHECK(last_ack_status() == MCAN_ACK_COMMITTED);
    for (unsigned i = 0; i < 5; ++i) {
        stub_advance_tick(80);
        (void)MT6701_ReadSample(&sample);
        send_sync_frame(0, 0, MCAN_SYNC_FEED);
        can_task();
        CHECK(g_pid_test.enabled);
    }
    g_pid_test.state = MOTOR_PID_HOLDING;
    can_task();
    CHECK(last_ack_status() == MCAN_ACK_DONE);
    send_compact(MCAN_CMD_MOVE, 90000, 0xFFFF, 0);
    CHECK(last_ack_status() == MCAN_ACK_DONE);
    send_compact(MCAN_CMD_MOVE, 45000, 0, 0);
    CHECK(last_ack_status() == MCAN_ACK_COMMITTED);
    stub_advance_tick(201);
    can_task();
    CHECK(!g_pid_test.enabled);
    send_sync_frame(0, 0, MCAN_SYNC_FEED);
    can_task();
    CHECK(!g_pid_test.enabled);
    (void)MT6701_ReadSample(&sample);
    send_compact(MCAN_CMD_MOVE, 45000, 0, 0);
    CHECK(last_ack_status() == MCAN_ACK_REJECTED);
}

static float actual_step_dps(void) {
    double p = (double)(g_tim_regs.PSC + 1u) * (double)(g_tim_regs.ARR + 1u);
    return (float)(72000000.0 / p / 2.0 * 360.0 / MotorStepper_GetStepsPerRev());
}

static void test_hardware_speed_limit_and_axis_defaults(void) {
    unsigned i;
    const uint32_t steps[] = {1600u, 6400u, 12800u};
    can_setup();
    CHECK(MotorCAN_GetProfile() == MOTOR_PROFILE_GANTRY);
    CHECK_NEAR(g_pid_test.max_speed, 1440, 0.001f);
    CHECK_NEAR(g_pid_test.ki, 0, 0.001f);
    MotorCAN_SetNodeId(5u);
    CHECK(MotorCAN_GetProfile() == MOTOR_PROFILE_GIMBAL);
    CHECK_NEAR(g_pid_test.max_speed, 1080, 0.001f);
    CHECK_NEAR(g_pid_test.kp, 16, 0.001f);
    CHECK_NEAR(g_pid_test.ki, 0, 0.001f);
    CHECK_NEAR(g_pid_test.kd, 0.25f, 0.001f);
    CHECK_NEAR(g_pid_test.deadband_enter, 0.30f, 0.001f);
    CHECK_NEAR(g_pid_test.deadband_exit, 0.38f, 0.001f);
    CHECK(MotorPID_Validate(&g_pid_test));
    /* RAM调参后重新选pf0，必须恢复从机固件中的整定值。 */
    g_pid_test.kp=8.4375f; g_pid_test.ki=0.5625f;
    g_pid_test.kd=0.703125f; g_pid_test.deadband_enter=0.05f;
    g_pid_test.deadband_exit=0.5f;
    MotorCAN_SetProfile(MOTOR_PROFILE_GIMBAL);
    CHECK_NEAR(g_pid_test.kp, 16, 0.001f);
    CHECK_NEAR(g_pid_test.ki, 0, 0.001f);
    CHECK_NEAR(g_pid_test.kd, 0.25f, 0.001f);
    CHECK_NEAR(g_pid_test.deadband_enter, 0.30f, 0.001f);
    CHECK_NEAR(g_pid_test.deadband_exit, 0.38f, 0.001f);
    MotorCAN_SetNodeId(NODE);
    CHECK(MotorCAN_GetProfile() == MOTOR_PROFILE_GANTRY);
    CHECK_NEAR(g_pid_test.kp, 15, 0.001f);
    CHECK_NEAR(g_pid_test.kd, 0.703125f, 0.001f);
    CHECK_NEAR(g_pid_test.deadband_enter, 0.45f, 0.001f);
    CHECK_NEAR(g_pid_test.deadband_exit, 0.5f, 0.001f);
    send_sdo_write_f32(MCAN_OD_MAX_SPEED, 1440.01f);
    can_task();
    CHECK(last_tx_is_abort());
    CHECK_NEAR(g_pid_test.max_speed, 1440, 0.001f);
    send_sdo_write_f32(MCAN_OD_MAX_SPEED, 1440.0f);
    can_task();
    CHECK(last_tx_is_ack());
    send_compact(MCAN_CMD_MOVE, 90000, 80u, 0u);
    send_compact(MCAN_CMD_SPEED, 1440001, 80u, 0u);
    CHECK(last_ack_status() == MCAN_ACK_REJECTED);
    send_compact(MCAN_CMD_SPEED, 1440000, 80u, 0u);
    CHECK(last_ack_status() == MCAN_ACK_RUNNING);
    g_pid_test.max_speed = 9999.0f;
    CHECK(!MotorPID_Validate(&g_pid_test));
    g_pid_test.vel_ref = 9999.0f;
    MotorPID_Update(&g_pid_test, 0, 0.1f);
    CHECK(g_pid_test.vel_cmd <= 1440.0f && g_pid_test.vel_ref <= 1440.0f);
    for (i=0u; i<3u; i++) {
        MotorStepper_Stop();
        MotorStepper_SetStepsPerRev(steps[i]);
        MotorStepper_SetVelocityDeg(9999.0f);
        CHECK(actual_step_dps() <= 1440.001f);
        MotorStepper_SetVelocity(-1000000.0f);
        CHECK(actual_step_dps() <= 1440.001f);
        MotorStepper_MoveSteps(20u, 1000000.0f);
        CHECK(actual_step_dps() <= 1440.001f);
    }
    MotorStepper_Stop();
}

static void send_init(uint8_t node, uint32_t session, uint16_t cookie, uint8_t length) {
    uint8_t d[8] = {MCAN_NMT_INIT, node, (uint8_t)session, (uint8_t)(session>>8),
        (uint8_t)(session>>16), (uint8_t)(session>>24), (uint8_t)cookie, (uint8_t)(cookie>>8)};
    stub_can_push(MCAN_COB_NMT,d,length);can_task();
}
static void init_quiet(unsigned count) {
    MT6701_Sample sample;
    for(unsigned i=0;i<count;i++) {
        stub_advance_tick(20u);CHECK(MT6701_ReadSample(&sample));can_task();
    }
}
static void check_init_ack(uint32_t session,uint16_t cookie,uint8_t status) {
    const CAN_Frame *f=stub_can_tx_last_id(0x380u|NODE);
    if(!f || f->dlc!=8u)printf("INIT ACK missing session=%lu cookie=%u expected=%u tx=%lu\n",(unsigned long)session,cookie,status,(unsigned long)stub_can_tx_count());
    CHECK(f && f->dlc==8u);
    if(!f || f->dlc!=8u)return;
    CHECK(f->data[0]==0u && f->data[3]==status);
    CHECK(((uint16_t)f->data[1]|((uint16_t)f->data[2]<<8))==cookie);
    CHECK(((uint32_t)f->data[4]|((uint32_t)f->data[5]<<8)|
          ((uint32_t)f->data[6]<<16)|((uint32_t)f->data[7]<<24))==session);
}
static void test_init_new_session_and_idempotence(void) {
    float kp;
    can_setup();kp=g_pid_test.kp;
    send_compact(MCAN_CMD_MOVE,90000,500u,0u);
    CHECK(g_pid_test.enabled);
    stub_can_clear_tx();send_init(NODE,100u,42u,8u);
    CHECK(!g_pid_test.enabled && !g_motor.enabled && !MotorStepper_IsRunning());
    CHECK(!MotorCAN_IsMotionAllowed());
    send_compact(MCAN_CMD_MOVE,45000,1u,0u);
    CHECK(last_ack_status()==MCAN_ACK_REJECTED && !g_pid_test.enabled);
    init_quiet(6);check_init_ack(100u,42u,MCAN_ACK_INIT_READY);
    CHECK(MotorCAN_IsMotionAllowed() && !g_motor.enabled && !g_pid_test.enabled);
    CHECK_NEAR(g_pid_test.kp,kp,0.0001f);
    CHECK_NEAR(MT6701_GetContinuousDegrees(),0,0.0001f);
    send_compact(MCAN_CMD_MOVE,45000,1u,0u);
    CHECK(last_ack_status()==MCAN_ACK_COMMITTED && g_pid_test.enabled);
    g_pid_test.integral=3.0f;
    send_init(NODE,100u,43u,8u);check_init_ack(100u,43u,MCAN_ACK_INIT_READY);
    CHECK(g_pid_test.enabled && g_motor.enabled);
    CHECK_NEAR(g_pid_test.target,45,0.001f);CHECK_NEAR(g_pid_test.integral,3,0.001f);
    send_compact(MCAN_CMD_MOVE,90000,0u,0u);
    CHECK(last_ack_status()==MCAN_ACK_REJECTED); /* 重复INIT未再清运动序号。 */
    send_init(NODE,99u,44u,8u);check_init_ack(99u,44u,MCAN_ACK_INIT_REJECTED);
    CHECK(g_pid_test.enabled); /* 过旧INIT不会干扰当前运动。 */
    send_init(0u,101u,45u,8u);init_quiet(6);
    check_init_ack(101u,45u,MCAN_ACK_INIT_READY);
    send_compact(MCAN_CMD_MOVE,10000,1u,0u);
    CHECK(last_ack_status()==MCAN_ACK_COMMITTED);
}
static void test_init_clears_group_transactions(void) {
    can_setup();MotorCAN_SetGroupId(1u);MotorCAN_TestSetCommitSeq(500u,1u);
    send_compact(MCAN_CMD_MOVE,90000,501u,MCAN_FLAG_STAGE_SYNC);
    CHECK(last_ack_status()==MCAN_ACK_READY);
    send_init(NODE,10u,1u,8u);init_quiet(6);
    check_init_ack(10u,1u,MCAN_ACK_INIT_READY);
    CHECK(MotorCAN_GetGroupId()==1u && !(MotorCAN_GetGroupStatus()&1u));
    send_sync_frame(1u,501u,MCAN_SYNC_COMMIT);can_task();
    CHECK(last_ack_status()==MCAN_ACK_FAULT && !g_pid_test.enabled);
    send_compact(MCAN_CMD_MOVE,45000,1u,MCAN_FLAG_STAGE_SYNC);
    CHECK(last_ack_status()==MCAN_ACK_READY);
    send_sync_frame(1u,1u,MCAN_SYNC_COMMIT);can_task();
    CHECK(last_ack_status()==MCAN_ACK_COMMITTED && g_pid_test.enabled);
    send_init(NODE,10u,2u,8u);check_init_ack(10u,2u,MCAN_ACK_INIT_READY);
    CHECK(g_pid_test.enabled); /* 同会话重发也不能清除组提交历史。 */
    send_compact(MCAN_CMD_MOVE,90000,0u,MCAN_FLAG_STAGE_SYNC);
    CHECK(last_ack_status()==MCAN_ACK_REJECTED);
}
static void test_init_invalid_busy_and_stop(void) {
    can_setup();stub_can_clear_tx();
    send_init(NODE+1u,10u,1u,8u);CHECK(stub_can_tx_count()==0u);
    send_init(NODE,10u,1u,7u);CHECK(stub_can_tx_count()==0u);
    send_init(NODE,0u,2u,8u);check_init_ack(0u,2u,MCAN_ACK_INIT_REJECTED);
    CHECK(MotorCAN_IsMotionAllowed());
    send_init(NODE,10u,3u,8u);
    send_init(NODE,11u,4u,8u);check_init_ack(11u,4u,MCAN_ACK_INIT_BUSY);
    send_init(NODE,10u,5u,8u); /* 同一pending会话只更新回显cookie。 */
    send_sdo_write(MCAN_SDO_WRITE_1,MCAN_OD_GROUP_ID,0,2u);can_task();
    CHECK(last_tx_is_abort() && tx_u32_at4()==MCAN_ABORT_STATE);
    CHECK(MotorCAN_GetGroupId()==0u);
    send_nmt(MCAN_NMT_START);can_task();CHECK(!g_motor.enabled);
    send_nmt(MCAN_NMT_STOP);can_task();
    check_init_ack(10u,5u,MCAN_ACK_INIT_REJECTED);
    init_quiet(6);CHECK(MotorCAN_GetState()==MCAN_STATE_STOPPED);
    CHECK(!MotorCAN_IsMotionAllowed());
    send_init(NODE,12u,6u,8u);init_quiet(6);
    check_init_ack(12u,6u,MCAN_ACK_INIT_READY);
    CHECK(MotorCAN_GetState()==MCAN_STATE_OPERATIONAL && !g_motor.enabled);
}

static void test_init_fresh_stationary_and_faults(void) {
    MT6701_Sample sample;
    can_setup();stub_can_clear_tx();send_init(NODE,20u,1u,8u);
    stub_advance_tick(120u);can_task();
    CHECK(last_ack_status()!=MCAN_ACK_INIT_READY); /* 同一个旧样本不证明静止。 */
    stub_advance_tick(MCAN_INIT_TIMEOUT_MS);can_task();
    check_init_ack(20u,1u,MCAN_ACK_INIT_REJECTED);
    CHECK(!MotorCAN_IsMotionAllowed() && !g_motor.enabled);

    can_setup();stub_can_clear_tx();send_init(NODE,21u,2u,8u);
    for(unsigned i=0;i<15;i++) {
        stub_advance_tick(20u);stub_i2c.raw+=20u;
        CHECK(MT6701_ReadSample(&sample));can_task();
    }
    CHECK(last_ack_status()!=MCAN_ACK_INIT_READY && !g_motor.enabled);
    init_quiet(6);check_init_ack(21u,2u,MCAN_ACK_INIT_READY);

    can_setup();MotorCAN_RaiseFault(MCAN_FAULT_POS_ERR,MCAN_FR_POS_ERR);
    send_init(NODE,22u,3u,8u);check_init_ack(22u,3u,MCAN_ACK_INIT_REJECTED);
    CHECK(MotorCAN_GetInfo()->fault_code==MCAN_FAULT_POS_ERR);
    send_compact(MCAN_CMD_MOVE,90000,1u,0u);
    CHECK(!g_pid_test.enabled && !g_motor.enabled);

    can_setup();MotorCAN_SetGroupId(1u);
    send_sync_frame(1u,1u,MCAN_SYNC_GROUP_STOP);can_task();
    send_init(NODE,23u,4u,8u);check_init_ack(23u,4u,MCAN_ACK_INIT_REJECTED);
    CHECK(MotorCAN_GetGroupStatus()&2u); /* 不清除组故障锁存。 */

    can_setup();send_init(NODE,24u,5u,8u);
    stub_i2c.mem_read_fail=1;
    for(unsigned i=0;i<MT6701_ERR_THRESHOLD;i++)CHECK(!MT6701_ReadSample(&sample));
    can_task();
    check_init_ack(24u,5u,MCAN_ACK_INIT_REJECTED);
    CHECK(!MotorCAN_IsMotionAllowed());

    can_setup();send_init(NODE,25u,6u,8u);
    stub_advance_tick(MCAN_INIT_TIMEOUT_MS-1u);
    send_init(NODE,25u,7u,8u);stub_advance_tick(1u);can_task();
    check_init_ack(25u,7u,MCAN_ACK_INIT_REJECTED); /* 重发不延长期限。 */
}
static void test_init_session_read_wrap_and_ack_retry(void) {
    uint8_t read_session[8]={MCAN_SDO_READ,0x14,0x21,0};
    uint8_t read_cap[8]={MCAN_SDO_READ,0x11,0x21,0};
    can_setup();send_init(NODE,0xFFFFFFFFu,1u,8u);init_quiet(6);
    check_init_ack(0xFFFFFFFFu,1u,MCAN_ACK_INIT_READY);
    send_init(NODE,1u,2u,8u);init_quiet(6);check_init_ack(1u,2u,MCAN_ACK_INIT_READY);
    send_init(NODE,0xFFFFFFFFu,3u,8u);check_init_ack(0xFFFFFFFFu,3u,MCAN_ACK_INIT_REJECTED);
    stub_can_push(0x600u|NODE,read_session,8u);can_task();
    CHECK(tx_u32_at4()==1u && last_sdo_tx()->data[0]==MCAN_SDO_READ_RESP_4);
    stub_can_push(0x600u|NODE,read_cap,8u);can_task();
    CHECK(tx_u32_at4()==7u && last_sdo_tx()->data[0]==MCAN_SDO_READ_RESP_1);
    send_sdo_write(MCAN_SDO_WRITE_4,MCAN_OD_INIT_SESSION,0,5u);can_task();
    CHECK(last_tx_is_abort() && tx_u32_at4()==MCAN_ABORT_READ_ONLY);
    send_init(NODE,2u,4u,8u);init_quiet(5);
    stub_can_clear_tx();stub_can_fail_next_ack();init_quiet(1);
    CHECK(last_ack_status()!=MCAN_ACK_INIT_READY);
    can_task();check_init_ack(2u,4u,MCAN_ACK_INIT_READY);
    CHECK(!g_motor.enabled && !g_pid_test.enabled);
    send_nmt(MCAN_NMT_RESET_COMM);can_task();
    stub_can_push(0x600u|NODE,read_session,8u);can_task();CHECK(tx_u32_at4()==0u);
}

static void output_read(uint8_t sub) {
    uint8_t d[8]={MCAN_SDO_READ,0x00,0x24,sub};
    stub_can_push(0x600u|MotorCAN_GetNodeId(),d,8u);can_task();
}
static void test_node_outputs(void) {
    uint8_t on[8]={MCAN_SDO_WRITE_1,0x00,0x24,1,1,0,0,0};
    can_setup();RelayControl_Init();
    CHECK(!RelayControl_GetOut0() && !RelayControl_GetOut1());
    send_sdo_write(MCAN_SDO_WRITE_1,MCAN_OD_OUTPUT,1,1);can_task();
    CHECK(last_tx_is_abort() && tx_u32_at4()==MCAN_ABORT_STATE);
    CHECK(!RelayControl_GetOut0());
    send_init(NODE,99u,1u,8u);init_quiet(6);
    CHECK(MotorCAN_IsMotionAllowed());
    send_sdo_write(MCAN_SDO_WRITE_1,MCAN_OD_OUTPUT,1,1);can_task();
    CHECK(last_tx_is_ack() && RelayControl_GetOut0() && !RelayControl_GetOut1());
    CHECK(stub_gpio_last(GPIOB,OUT0_Pin)==GPIO_PIN_SET);
    send_sdo_write(MCAN_SDO_WRITE_1,MCAN_OD_OUTPUT,1,1);can_task();
    CHECK(last_tx_is_ack() && RelayControl_GetOut0());
    send_sdo_write(MCAN_SDO_WRITE_1,MCAN_OD_OUTPUT,2,1);can_task();
    CHECK(last_tx_is_ack() && RelayControl_GetOut0() && RelayControl_GetOut1());
    output_read(1);CHECK(last_sdo_tx()->data[0]==MCAN_SDO_READ_RESP_1 && tx_u32_at4()==1u);
    output_read(2);CHECK(tx_u32_at4()==1u);
    send_sdo_write(MCAN_SDO_WRITE_1,MCAN_OD_OUTPUT,0,1);can_task();
    CHECK(last_tx_is_abort() && tx_u32_at4()==MCAN_ABORT_SUB_NOT_EXIST);
    send_sdo_write(MCAN_SDO_WRITE_1,MCAN_OD_OUTPUT,3,1);can_task();CHECK(last_tx_is_abort());
    send_sdo_write(MCAN_SDO_WRITE_1,MCAN_OD_OUTPUT,1,2);can_task();
    CHECK(last_tx_is_abort() && tx_u32_at4()==MCAN_ABORT_RANGE && RelayControl_GetOut0());
    send_sdo_write(MCAN_SDO_WRITE_4,MCAN_OD_OUTPUT,1,0);can_task();
    CHECK(last_tx_is_abort() && tx_u32_at4()==MCAN_ABORT_TYPE && RelayControl_GetOut0());
    send_nmt(MCAN_NMT_STOP);can_task();CHECK(RelayControl_GetOut0() && RelayControl_GetOut1());
    send_sdo_write(MCAN_SDO_WRITE_1,MCAN_OD_OUTPUT,1,0);can_task();
    CHECK(last_tx_is_ack() && !RelayControl_GetOut0() && RelayControl_GetOut1());
    send_sdo_write(MCAN_SDO_WRITE_1,MCAN_OD_OUTPUT,1,1);can_task();CHECK(last_tx_is_abort());
    send_init(NODE,100u,2u,8u);
    CHECK(RelayControl_GetOut1());
    send_sdo_write(MCAN_SDO_WRITE_1,MCAN_OD_OUTPUT,2,0);can_task();
    CHECK(last_tx_is_ack() && !RelayControl_GetOut1());
    init_quiet(6);
    /* 普通节点4已验证；再验证运行时换号后只接受新地址，功能不变。 */
    MotorCAN_SetNodeId(6u);stub_can_clear_tx();
    stub_can_push(0x600u|NODE,on,8u);can_task();CHECK(!RelayControl_GetOut0());
    stub_can_push(0x606u,on,8u);can_task();CHECK(RelayControl_GetOut0());
    CHECK(stub_can_tx_last_id(0x586u)->data[0]==MCAN_SDO_WRITE_ACK);
    /* 错误DLC不得改变输出。 */
    on[4]=0;stub_can_push(0x606u,on,7u);can_task();CHECK(RelayControl_GetOut0());
    MotorCAN_SetNodeId(NODE);RelayControl_Init();
}

int main(void) {
    printf("== host regression tests ==\n");

    test_pid_d_wrap();
    test_pid_holding_exit();
    test_pid_brake_then_hold_profiles();
    test_pid_braking_waits_for_reference_stop();
    test_pid_settling_interruption_guards();
    test_pid_settling_limits_and_tracking();
    test_pid_braking_preserves_holding_hysteresis();
    test_pid_ff_lifecycle();
    test_pid_validation_and_soft();
    test_pid_disable_and_rebase();

    test_stepper_low_rate_not_starved();
    test_stepper_full_period_reload();
    test_stepper_preload_lifecycle();
    test_stepper_final_pulse_and_target_clear();
    test_stepper_direction_cache();

    test_mt6701_uninit_health();
    test_mt6701_samples();
    test_feedback_scheduler();

    test_can_start_gates();
    test_can_group_gate();
    test_can_param_validation();
    test_can_mode_switch_no_jump();
    test_can_coordinate_latch_recovery();
    test_can_ptp_link_timeout_report_only();
    test_can_wrong_group_sync_not_feed();
    test_can_expired_commit_and_old_seq();
    test_can_abort_matches_transaction();
    test_can_short_frame_ignored();
    test_can_local_fault_stops_motion_immediately();
    test_can_open_loop_gate();

    test_compact_move_speed_and_replay();
    test_compact_group_stop_invalidates_stage();
    test_compact_broadcast_feed_done_and_timeout();
    test_init_new_session_and_idempotence();
    test_init_clears_group_transactions();
    test_init_invalid_busy_and_stop();
    test_init_fresh_stationary_and_faults();
    test_init_session_read_wrap_and_ack_retry();

    test_hardware_speed_limit_and_axis_defaults();
    test_node_outputs();
    printf("checks=%d failures=%d\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
