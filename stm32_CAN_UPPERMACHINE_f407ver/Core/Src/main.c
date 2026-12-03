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
#include "can_bus_config.h"
#include "can_master.h"
#include "can_group.h"
#include "can_cli.h"
#include "motion_manager.h"
#include "pick_task.h"
#include "vision_port.h"
#include "vision_link.h"
#include "trajectory_generator.h"
#include "job_manager.h"
#include "uart.h"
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
CAN_HandleTypeDef hcan1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;
DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart2_tx;

/* USER CODE BEGIN PV */

/* ========================================================================= */
/*  CAN 主站: 节点表 + 回调                                                   */
/* ========================================================================= */
static CanMaster g_can;
static CanGroup  g_group;

static const CanNodeConfig g_can_nodes[] = {
    /* id, name, hb_ms, fb_ms, ctrl_ms, hb_to, fb_to, want_cont, want_profile(0xFF=不设), keepalive */
    {  1,  "M1",  1000,   10,     10,      0,     0,     1,        1,         1 },
    {  2,  "M2",  1000,   10,     10,      0,     0,     1,        1,         1 },
    {  3,  "M3",  1000,   10,     10,      0,     0,     1,        1,         1 },
    {  4,  "M4",  1000,   10,     10,      0,     0,     1,        1,         1 },  /* 龙门 */
    {  5,  "R",   1000,   10,     10,      0,     0,     1,        0,         1 },
    /* 需要更多节点时在此追加, 并把 CAN_MASTER_MAX_NODES 调大 */
};

/* 接收过滤的功能码块 (ID[10:7]): EMCY/SYNC(1) TPDO1(3) TPDO2(5) SYNC_ACK(7) TSDO(B) HB(E) */
static const uint8_t g_can_func_blocks[] = { 0x1u, 0x3u, 0x5u, 0x7u, 0xBu, 0xEu };

static void can_on_state(void *ctx, CanNode *n, CanNodeState old_s, CanNodeState now)
{
    (void)ctx; (void)old_s;
    /* app 层可在此做联锁; 示例: 掉线即告警 */
    (void)n; (void)now;
}

static void can_on_tpdo1(void *ctx, CanNode *n)
{
    (void)ctx; (void)n;
}

static void can_on_emcy(void *ctx, CanNode *n, uint16_t code, uint16_t reg)
{
    (void)ctx; (void)n; (void)code; (void)reg;
}

static void can_on_sync_ack(void *ctx, CanNode *n, uint8_t group, uint16_t seq,
                            uint8_t status)
{
    (void)ctx;
    CanGroup_OnSyncAck(&g_group, n, group, seq, status);
}

static const CanMasterCallbacks g_can_cb = {
    can_on_state,
    can_on_tpdo1,
    can_on_emcy,
    can_on_sync_ack,
};

/* ========================================================================= */
/*  CAN 行为演示 (默认关; 置 1 上电后自动正转 2 圈, 供联调)                   */
/* ========================================================================= */
#define CAN_APP_DEMO   0
#if CAN_APP_DEMO
static uint8_t g_can_demo_done;
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_CAN1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_CAN1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  /* CAN 主站管理机制: 500kbps + 功能码过滤 + 节点表 (MX_CAN1_Init 已完成 GPIO/时钟) */
  {
      CanPortConfig port_cfg;
      port_cfg.hcan             = &hcan1;
      port_cfg.pclk_hz          = CAN_APP_PCLK_HZ;
      port_cfg.bitrate          = CAN_APP_BITRATE;
      port_cfg.slave_start_bank = CAN_APP_SLAVE_START_BANK;
      port_cfg.func_blocks      = g_can_func_blocks;
      port_cfg.func_block_count = (uint8_t)(sizeof(g_can_func_blocks) / sizeof(g_can_func_blocks[0]));

      if (CanMaster_Init(&g_can, &port_cfg,
                         g_can_nodes, (uint8_t)(sizeof(g_can_nodes) / sizeof(g_can_nodes[0])),
                         &g_can_cb, 0) != 0) {
          Error_Handler();
      }
  }

  /* INIT在任何用户运动之前启动；探测/应答/反馈确认均非阻塞。 */
  if (CanMaster_RequestInit(&g_can, HAL_GetTick()) != 0) Error_Handler();

  /* v1.4 组同步: 默认组 1, 成员由 CLI `group init` 配置 */
  (void)CanGroup_Init(&g_group, &g_can, 1, 0, 0);

  /* XYZ 统一运动管理器: X=1+2 组, Y=3, Z=4 */
  if (Motion_Init(&g_can, &g_group) != 0) Error_Handler();
  Pick_Init(&g_can, &g_group);
  Trajectory_Init(&g_can);
  Job_Init(&g_can);

  /* 串口命令行 (USART1, DMA 环形收 + 链式发) */
  UART_Init();
  if (UART_Open(UART_P1) != UART_OK) Error_Handler();
  if (UART_Open(UART_P2) != UART_OK) Error_Handler();
  if (VisionPort_Init() != UART_OK) Error_Handler();
  CanCli_Init(&g_can, &g_group);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    UART_Task();          /* 收字符 → 帧回调 (CLI 组行/解析/提交请求) */
    CanMaster_Task(&g_can, HAL_GetTick());
    {
      uint32_t now = HAL_GetTick();   /* 覆盖本次 CAN 批次已处理帧时间 */
      CanGroup_Task(&g_group, now);
      Motion_Task(now);   /* 自动配置/使能/提交/完成判断/仲裁 */
      Pick_Task(now);   /* 非阻塞取放步骤表；不会上电自动启动 */
      Vision_Task(now);
      {
          VisionResult result;
          /* preview结果只缓存，不会被此执行入口消费。 */
          if (!Job_IsActive() && Vision_TakeResult(&result) && result.status == 0u)
              (void)Trajectory_Start(&result, now);
      }
      Trajectory_Task(now);
      Job_Task(now);
    }

#if CAN_APP_DEMO
    if (!g_can_demo_done) {
        CanNode *n = CanMaster_Find(&g_can, 1);
        if (n && n->state == CAN_NODE_OP && n->mode_probed) {
            CanMaster_MoveTurns(&g_can, 1, 2.0f);   /* 正转 2 圈 */
            g_can_demo_done = 1;
        }
    }
#endif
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 6;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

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
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  /* DMA2_Stream7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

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
