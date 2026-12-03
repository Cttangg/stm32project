/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mt6701.h"
#include "uart.h"
#include "relay_control.h"
#include "tmc2209.h"
#include "motor_pid.h"
#include "motor_stepper.h"
#include "motor_feedback.h"
#include "can.h"
#include "motor_can.h"
#include <string.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;

/* USER CODE BEGIN PV */
static uint32_t g_last_report = 0;
/* 电机 X 句柄 (全局, 供应用各模块使用) */
TMC2209_HandleTypeDef motor_x;
/* 位置闭环 PID */
MotorPID g_pid;
static uint32_t g_last_ctrl = 0;   /* PID 更新节拍 */
/* 串口命令行缓冲 */
#define CMD_BUF_SIZE 64
static char     g_cmd_buf[CMD_BUF_SIZE];
static uint16_t g_cmd_len = 0;
/* 编码器健康巡检节拍 */
static uint32_t g_last_health = 0;
/* 反馈采样调度 (dt 对应相邻有效样本; 长间隔/坐标失效禁止自动追旧目标) */
static MotorFeedback g_fb;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_CAN_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void send_str(const char *s) {
    uint16_t w;
    UART_Send(UART_P1, (const uint8_t *)s, (uint16_t)strlen(s), &w);
}

static void send_putdec(uint32_t n) {
    char buf[12]; uint8_t i = 0;
    if (n == 0) { send_str("0"); return; }
    while (n) { buf[i++] = (char)('0' + (n % 10)); n /= 10; }
    for (uint8_t j = 0; j < i / 2; j++) {
        char t = buf[j]; buf[j] = buf[i - 1 - j]; buf[i - 1 - j] = t;
    }
    buf[i] = 0;
    send_str(buf);
}

/* 输出浮点数, 2 位小数, 带符号, 如 "-12.34" */
static void send_putfloat(float v) {
    uint32_t ip, dp;
    if (v < 0.0f) { send_str("-"); v = -v; }
    ip = (uint32_t)v;
    dp = (uint32_t)((v - (float)ip) * 100.0f + 0.5f);
    if (dp >= 100) { dp -= 100; ip++; }
    send_putdec(ip);
    send_str(".");
    if (dp < 10) send_str("0");
    send_putdec(dp);
}

/* 输出 0~360° 一位小数, 如 "117.3" */
static void send_putdeg(float deg) {
    while (deg >= 360.0f) deg -= 360.0f;
    while (deg < 0.0f)    deg += 360.0f;
    send_putfloat(deg);
}

/* 输出 4 位十六进制, 如 "0x2001" */
static void send_puthex16(uint16_t v) {
    const char *h = "0123456789ABCDEF";
    char b[5];
    int i;
    for (i = 0; i < 4; i++) b[i] = h[(v >> (12 - 4 * i)) & 0xF];
    b[4] = 0;
    send_str("0x");
    send_str(b);
}

/* ── 串口命令行 (Linux tty 风格) ── */
static void send_line(const char *s) {
    send_str(s);
    send_str("\r\n");
}

/* 执行一行命令 */
static void motor_cmd_process(char *line) {
    char *cmd = line, *arg;
    long v;

    while (*cmd == ' ' || *cmd == '\t') cmd++;
    arg = cmd;
    while (*arg && *arg != ' ' && *arg != '\t') arg++;
    if (*arg) { *arg = 0; arg++; }
    while (*arg == ' ' || *arg == '\t') arg++;

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        send_line("cmds:");
        send_line("  enable 0/1 | ms 8/16/32/64 | dir 0/1 | step N");
        send_line("  pos <deg 0-360>      set PID target & lock");
        send_line("  pid on/off           enable/disable PID");
        send_line("  pkp <v> pki <v> pkd <v>   online tune gains");
        send_line("  can                  show CAN status/registers");
        send_line("  node <1-127>         set CAN node id (RAM)");
        send_line("  profile 0/1          gimbal / gantry parameter set");
        send_line("  group [0-255]        show/set CAN group id (v1.4)");
        send_line("  cantx                send one TPDO1 now (TX test)");
        return;
    }
    if (strcmp(cmd, "can") == 0) {
        const MotorCAN_Info *ci = MotorCAN_GetInfo();
        const CAN_Stats *cs = CAN_GetStats();
        send_str("CAN node="); send_putdec(ci->node_id);
        send_str(" state=");  send_putdec(ci->state);
        send_str(" online="); send_putdec(ci->online);
        send_str(" profile="); send_putdec(MotorCAN_GetProfile());
        send_line("");
        send_str("  fault="); send_puthex16(ci->fault_code);
        send_str(" reg=");     send_puthex16(ci->fault_reg);
        send_str(" rx=");      send_putdec(cs->rx_frames);
        send_str(" tx=");      send_putdec(cs->tx_frames);
        send_str(" txerr=");   send_putdec(cs->tx_fail);
        send_line("");
        send_str("  busoff="); send_putdec(cs->bus_off);
        send_str(" lost=");    send_putdec(cs->busoff_count);
        send_str(" tec=");     send_putdec(cs->tec);
        send_str(" rec=");     send_putdec(cs->rec);
        send_line("");
        send_str("  MCR="); send_puthex16((uint16_t)hcan.Instance->MCR);
        send_str(" MSR=");  send_puthex16((uint16_t)hcan.Instance->MSR);
        send_str(" TSR=");  send_puthex16((uint16_t)hcan.Instance->TSR);
        send_str(" ESR=");  send_puthex16((uint16_t)hcan.Instance->ESR);
        send_line("");
        return;
    }
    if (strcmp(cmd, "cantx") == 0) {
        MotorCAN_SendTpdo1Now();   /* 立即发一帧 TPDO1, 验证发送通路 */
        send_line("OK: TPDO1 sent");
        return;
    }
    if (strcmp(cmd, "node") == 0) {
        v = strtol(arg, NULL, 10);
        if (v < 1 || v > 127) { send_line("ERR: node 1..127"); return; }
        MotorCAN_SetNodeId((uint8_t)v);
        send_str("OK: node="); send_putdec(MotorCAN_GetNodeId()); send_line("");
        return;
    }
    if (strcmp(cmd, "profile") == 0) {
        v = strtol(arg, NULL, 10);
        if (v != 0 && v != 1) { send_line("ERR: profile 0/1"); return; }
        MotorCAN_SetProfile((uint8_t)v);
        send_str("OK: profile="); send_putdec(MotorCAN_GetProfile()); send_line("");
        return;
    }
    if (strcmp(cmd, "group") == 0) {
        if (*arg) {
            v = strtol(arg, NULL, 10);
            if (v < 0 || v > 255) { send_line("ERR: group 0..255"); return; }
            MotorCAN_SetGroupId((uint8_t)v);
        }
        send_str("group="); send_putdec(MotorCAN_GetGroupId());
        send_str(" armed/fault="); send_putdec(MotorCAN_GetGroupStatus());
        send_line("");
        return;
    }
    if (strcmp(cmd, "enable") == 0) {
        v = strtol(arg, NULL, 10);
        if (v) {
            if (!MotorCAN_IsMotionAllowed()) {
                send_line("ERR: NMT/stop/fault latch blocks enable");
                return;
            }
            TMC2209_Enable(&motor_x);
        } else {
            MotorPID_Disable(&g_pid);
            MotorStepper_Stop();
            TMC2209_Disable(&motor_x);
        }
        send_str("OK: enabled="); send_putdec(motor_x.enabled); send_line("");
        return;
    }
    if (strcmp(cmd, "ms") == 0) {
        int new_ms = 8;
        v = strtol(arg, NULL, 10);
        /* 运动中改细分会改变物理位移换算, 必须先停 */
        if (g_pid.enabled || MotorStepper_IsRunning()) {
            send_line("ERR: stop motion before changing microstep");
            return;
        }
        switch (v) {
            case 8:  TMC2209_SetMicrostep(&motor_x, TMC2209_MICROSTEP_8);  new_ms = 8;  break;
            case 16: TMC2209_SetMicrostep(&motor_x, TMC2209_MICROSTEP_16); new_ms = 16; break;
            case 32: TMC2209_SetMicrostep(&motor_x, TMC2209_MICROSTEP_32); new_ms = 32; break;
            case 64: TMC2209_SetMicrostep(&motor_x, TMC2209_MICROSTEP_64); new_ms = 64; break;
            default: send_line("ERR: ms must be 8/16/32/64"); return;
        }
        /* 细分只影响 deg/s → steps/s 换算层, 不改 PID 参数 */
        MotorStepper_SetStepsPerRev((uint32_t)(MOTOR_FULL_STEPS_PER_REV * (float)new_ms));
        send_str("OK: microstep="); send_putdec((uint32_t)v); send_line("");
        return;
    }
    if (strcmp(cmd, "dir") == 0) {
        v = strtol(arg, NULL, 10);
        if (v != 0 && v != 1) { send_line("ERR: dir must be 0/1"); return; }
        if (g_pid.enabled || MotorStepper_IsRunning()) {
            send_line("ERR: stop motion before changing dir");
            return;
        }
        /* 统一走 stepper 安全改向, 避免 DIR 缓存分裂/破坏时序 */
        MotorStepper_SetDirection((TMC2209_Dir)v);
        send_str("OK: dir="); send_putdec(motor_x.dir); send_line("");
        return;
    }
    if (strcmp(cmd, "step") == 0) {
        v = strtol(arg, NULL, 10);
        if (v <= 0) { send_line("ERR: step must be > 0"); return; }
        if (g_pid.enabled) { send_line("ERR: pid active, 'pid off' first"); return; }
        if (!MotorCAN_IsMotionAllowed()) { send_line("ERR: NMT/stop/fault latch blocks motion"); return; }
        if (!motor_x.enabled) { send_line("ERR: motor disabled, send 'enable 1' first"); return; }
        MotorStepper_MoveSteps((uint32_t)v, 500);   /* 非阻塞, 500 steps/s */
        send_str("OK: moving "); send_putdec((uint32_t)v); send_line(" steps");
        return;
    }
    if (strcmp(cmd, "pos") == 0) {
        float target = strtof(arg, NULL);
        if (!MotorPID_IsFinite(target) || target < 0.0f || target >= 360.0f) {
            send_line("ERR: pos must be finite 0~359.9");
            return;
        }
        if (!MotorCAN_IsClosedLoopAllowed()) {
            send_line("ERR: closed-loop gate (operational/enabled/encoder) failed");
            return;
        }
        MotorPID_SetTarget(&g_pid, target);   /* 清旧前馈 */
        send_str("OK: target="); send_putdeg(g_pid.target); send_line("");
        return;
    }
    if (strcmp(cmd, "pid") == 0) {
        if (strcmp(arg, "off") == 0) {
            MotorPID_Disable(&g_pid);
            MotorStepper_Stop();
            send_line("OK: pid off");
            return;
        }
        if (strcmp(arg, "on") == 0) {
            float lock_deg;
            if (!MotorCAN_GetControlFeedback(&lock_deg)) {
                send_line("ERR: closed-loop gate (operational/enabled/feedback) failed");
                return;
            }
            MotorPID_SetTarget(&g_pid, lock_deg);   /* 新鲜反馈锁定, 不追旧目标/前馈 */
            send_line("OK: pid on");
            return;
        }
        send_str("  kp="); send_putfloat(g_pid.kp);
        send_str(" ki="); send_putfloat(g_pid.ki);
        send_str(" kd="); send_putfloat(g_pid.kd);
        send_str(" en="); send_putdec(g_pid.enabled); send_line("");
        return;
    }
    if (strcmp(cmd, "pkp") == 0) {
        float f = strtof(arg, NULL);
        if (!MotorPID_IsFinite(f) || f < 0.0f) { send_line("ERR: kp must be finite >= 0"); return; }
        g_pid.kp = f;
        send_str("OK: kp="); send_putfloat(g_pid.kp); send_line("");
        return;
    }
    if (strcmp(cmd, "pki") == 0) {
        float f = strtof(arg, NULL);
        if (!MotorPID_IsFinite(f) || f < 0.0f) { send_line("ERR: ki must be finite >= 0"); return; }
        g_pid.ki = f;
        send_str("OK: ki="); send_putfloat(g_pid.ki); send_line("");
        return;
    }
    if (strcmp(cmd, "pkd") == 0) {
        float f = strtof(arg, NULL);
        if (!MotorPID_IsFinite(f) || f < 0.0f) { send_line("ERR: kd must be finite >= 0"); return; }
        g_pid.kd = f;
        send_str("OK: kd="); send_putfloat(g_pid.kd); send_line("");
        return;
    }
    send_line("ERR: unknown command (help)");
}

/* 逐字节接收: 累积到换行后执行命令 */
static void cmd_rx_cb(UART_Port port, uint8_t *data, uint16_t len) {
    (void)port;
    while (len--) {
        char c = (char)*data++;
        if (c == '\n' || c == '\r') {
            if (g_cmd_len > 0) {
                g_cmd_buf[g_cmd_len] = 0;
                g_cmd_len = 0;
                motor_cmd_process(g_cmd_buf);
                send_str("> ");   /* tty 提示符 */
            }
        } else if (g_cmd_len < CMD_BUF_SIZE - 1) {
            g_cmd_buf[g_cmd_len++] = c;
        }
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  /* 通用串口库: 基于 CubeMX 的 HAL_UART + DMA 环形接收 */
  UART_Init();
  if (UART_Open(UART_P1) != UART_OK) {
      Error_Handler();
  }

  send_str("\r\n=== 42Motor Angle (STM32F103) ===\r\n");

  send_str("MT6701: ");
  {
      int ok = 0, try;
      for (try = 0; try < 3; try++) {   /* 热插拔可能导致 I2C BUSY, 重试 */
          if (MT6701_Init() == 0) { ok = 1; break; }
          HAL_Delay(100);
      }
      /* 编码器缺失不再死等: 继续初始化 CAN, 由健康巡检上报故障 (需求 d) */
      send_str(ok ? "OK\r\n" : "FAILED (no sensor? CAN still up)\r\n");
  }

  /* 注册电机 X 实例: 绑定 CubeMX 生成的 GPIO (MX_GPIO_Init 已配好引脚/时钟) */
  TMC2209_Init(&motor_x, &(TMC2209_PinConfig){
      .en   = {EN_GPIO_Port,   EN_Pin},
      .step = {STEP_GPIO_Port, STEP_Pin},
      .dir  = {DIR_GPIO_Port,  DIR_Pin},
      .ms1  = {MS1_GPIO_Port,  MS1_Pin},
      .ms2  = {MS2_GPIO_Port,  MS2_Pin},
  });
  send_str("MOTOR_X: registered\r\n");

  /* STEP 脉冲引擎: TIM3 硬件定时器非阻塞产生脉冲 */
  MotorStepper_Init(&motor_x, &htim3);

  /* 注册串口命令帧 (逐字节, 换行触发) */
  static UART_Frame cmd_frame = {
      .header_len = 0,
      .callback   = cmd_rx_cb,
  };
  UART_RegisterFrame(UART_P1, &cmd_frame);

  send_line("--- motor debug shell ---");
  send_line("> enable 0/1 | ms 8/16/32/64 | dir 0/1 | step N | pos <deg> | pid | pkp/pki/pkd | help");
  send_str("> ");

  /* 位置闭环 PID 初始化 */
  MotorPID_Init(&g_pid);
  MotorFeedback_Reset(&g_fb);
  g_last_ctrl = HAL_GetTick();
  g_last_report = HAL_GetTick();

  /* CAN 从机: 500kbps + 协议层 (节点号见 MOTOR_CAN_NODE_ID) */
  send_str("CAN node ");
  send_putdec(MOTOR_CAN_NODE_ID);
  send_str(": ");
  if (CAN_Init(MOTOR_CAN_NODE_ID) != CAN_OK) {
      send_str("FAILED\r\n");
  } else {
      send_str("OK (500kbps)\r\n");
  }
  MotorCAN_Init(&motor_x, &g_pid, MOTOR_CAN_NODE_ID);
  g_last_health = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    UART_Task();
    MotorCAN_Task();

    /* 50ms 编码器健康巡检: I2C 锁死/无应答 → 上报故障 (并尝试总线恢复) */
    if (HAL_GetTick() - g_last_health >= 50) {
        uint8_t hs;
        g_last_health = HAL_GetTick();

        /* 长恢复 (9 脉冲 + STOP) 可能阻塞 ~21ms, 单次 I2C 读超时上限 10ms.
           禁止在运动状态执行恢复: 先停机, 再尝试恢复. */
        if (!MT6701_IsHealthy() &&
            (g_pid.enabled || MotorStepper_IsRunning())) {
            MotorPID_Disable(&g_pid);
            MotorStepper_Stop();
        }

        hs = MT6701_CheckHealth();
        if (hs == 1) {
            MotorCAN_RaiseFault(MCAN_FAULT_I2C_LOCK, MCAN_FR_I2C);
            MotorCAN_ClearFault(MCAN_FR_ENC_MISS);
        } else if (hs == 2) {
            MotorCAN_RaiseFault(MCAN_FAULT_ENC_MISSING, MCAN_FR_ENC_MISS);
            MotorCAN_ClearFault(MCAN_FR_I2C);
        } else {
            MotorCAN_ClearFault(MCAN_FR_I2C);
            MotorCAN_ClearFault(MCAN_FR_ENC_MISS);
        }
    }

    /* 5ms PID 更新: 读角度 → PID → 更新速度参考.
       STEP 脉冲由硬件定时器独立生成, 此处只更新定时器频率/方向, 不阻塞.
       注意: 仅当 PID 使能时才用 vel_ref 驱动步进引擎, 否则会把手动
       MotorStepper_MoveSteps('step' 命令) 起的脉冲在 5ms 内 Stop 掉. */
    if (HAL_GetTick() - g_last_ctrl >= 5) {
        uint32_t now = HAL_GetTick();
        float nominal_dt = (float)(now - g_last_ctrl) * 0.001f;
        MT6701_Sample s;
        MotorFeedbackResult fr;
        uint8_t must_stop;

        g_last_ctrl = now;

        /* 每次都读“有效样本 + 时间戳”; 不再用 ReadDegrees()==0 判失败,
           也不在同一表达式里读取 turns 输出 (求值顺序不可靠). */
        (void)MT6701_ReadSample(&s);
        MotorFeedback_Process(&g_fb, &s, g_pid.pos_mode, nominal_dt, &fr);
        MotorCAN_DiagEncoder(fr.raw_valid);

        /* 坐标表示切换 (WRAP<->CONT): 只有拿到新表示下的可用样本才重基准;
           完成前 coord_dirty 会让闭环门禁拒绝启动. */
        if (fr.usable && g_pid.coord_dirty) {
            MotorPID_RebasePosition(&g_pid, fr.value);
        }

        /* 坐标失效必须立即停; 原始样本短时失败且未达错误阈值时可保持现有输出 */
        must_stop = (uint8_t)(fr.coordinate_bad || fr.long_gap ||
                    (!fr.raw_valid &&
                     MT6701_GetConsecutiveErrors() >= MT6701_ERR_THRESHOLD));
        if (!fr.usable) {
            if (must_stop && g_pid.enabled) {
                MotorPID_Disable(&g_pid);
                MotorStepper_Stop();
            }
        } else {
            float dt = fr.dt;
            if (!(dt > 0.0f) || dt > 0.5f) dt = nominal_dt;

            MotorPID_Update(&g_pid, fr.value, dt);
            if (g_pid.enabled) {
                /* PID 输出到 STEP 之前再次校验完整闭环门禁 */
                if (MotorCAN_IsClosedLoopAllowed()) {
                    MotorStepper_SetVelocityDeg(g_pid.vel_ref);
                } else {
                    MotorPID_Disable(&g_pid);
                    MotorStepper_Stop();
                }
            }
        }
    }

    /* 每 10ms 输出 VOFA+ firewater:
       angle,target,error,vel_cmd,vel_ref,d_term,i_term */
    if (HAL_GetTick() - g_last_report >= 10) {
        g_last_report = HAL_GetTick();
        send_putfloat(g_pid.current);   /* 与 PID 同源 (单圈/连续模式自适应) */
        send_str(",");
        send_putfloat(g_pid.target);
        send_str(",");
        send_putfloat(MotorPID_GetError(&g_pid));
        send_str(",");
        send_putfloat(g_pid.vel_cmd);
        send_str(",");
        send_putfloat(g_pid.vel_ref);
        send_str(",");
        send_putfloat(g_pid.d_term);
        send_str(",");
        send_putfloat(g_pid.i_term);
        send_str("\r\n");
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 9;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_6TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = DISABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = DISABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, EN_Pin|DIR_Pin|STEP_Pin|MS2_Pin
                          |MS1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, OUT0_Pin|OUT1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : EN_Pin DIR_Pin STEP_Pin MS2_Pin
                           MS1_Pin */
  GPIO_InitStruct.Pin = EN_Pin|DIR_Pin|STEP_Pin|MS2_Pin
                          |MS1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : OUT0_Pin OUT1_Pin */
  GPIO_InitStruct.Pin = OUT0_Pin|OUT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* 受保护初始化修正: CubeMX 当前把 EN 初值配成低(使能). 在编码器初始化
     重试之前就保持驱动禁止, 避免上电即使能. 后续 .ioc 建议: 将 EN 的
     GPIO output level 设为 High (TMC2209 EN 低有效). */
  HAL_GPIO_WritePin(EN_GPIO_Port, EN_Pin, GPIO_PIN_SET);
  RelayControl_Init();  /* 按各路有效极性关闭输出。 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
