/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 第四次作业：TIM2_CH1 出 50Hz PWM 驱动 SG90 定角旋转
  ******************************************************************************
  * 全部代码都写在本文件里（CubeMX 只生成 时钟 / TIM2 / GPIO 三个初始化函数）：
  *   PA0 (TIM2_CH1) → 舵机信号     PB4=SCL / PB3=SDA → OLED（软件 I2C）
  *   PA9/PA10       → USART1 115200，printf 直接打印
  *   PA8 = +15°、PB10 = -15°（进阶 A，输入上拉，另一端接 GND）
  *
  * 必做：0°→45°→90°→135°→180°，每点停 1 秒，OLED 三行 + 串口同步
  * 进阶 A：按键 ±15°，限幅 0~180°，消抖 20ms，角度一变立刻动，不等松手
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
#include "OLED.h"     /* 培训资料那套 8x16 OLED 驱动，软件 I2C，SCL=PB4、SDA=PB3 */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---- 舵机：PSC=71、ARR=19999 → 1 个计数 = 1us，CCR 数值 = 脉宽微秒数 ---- */
#define SERVO_CCR_MIN     550u      /* 安全下限（约 2°，别顶机械限位） */
#define SERVO_CCR_MAX     2450u     /* 安全上限（约 178°） */
#define SERVO_CCR_MID     1500u     /* 中位 90° */
#define SERVO_ANGLE_MIN   2.0f
#define SERVO_ANGLE_MAX   178.0f

/* ---- 作业节奏 ---- */
#define SEQ_STEP_MS       1000u     /* 每个角度停 1 秒 */
#define SEQ_HOLD_MS       5000u     /* 手动模式 5 秒不按键回自动序列 */
#define KEY_STEP_DEG      15.0f
#define KEY_DEBOUNCE_MS   20u

/* ---- 按键事件位 ---- */
#define KEY_EVT_NONE      0x00u
#define KEY_EVT_PLUS      0x01u
#define KEY_EVT_MINUS     0x02u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
UART_HandleTypeDef huart1;

/* 必做序列 */
static const uint8_t SEQ[5] = { 0u, 45u, 90u, 135u, 180u };
#define SEQ_NUM 5u

static uint8_t  s_target     = 0u;      /* 目标角度（整数度） */
static uint8_t  s_last_shown = 0xFFu;   /* 上次显示过的角度，0xFF = 还没有 */
static uint8_t  s_manual     = 0u;      /* 0 = 自动序列，1 = 按键手动 */
static uint8_t  s_seq_idx    = 0u;
static uint32_t s_t_step     = 0u;
static uint32_t s_t_key      = 0u;
static uint16_t s_ccr        = SERVO_CCR_MID;

/* 按键对象的内部状态（PA8 / PB10） */
static uint8_t  s_raw_last[2]  = { 1u, 1u };   /* 上次采到的原始电平，1 = 松开 */
static uint8_t  s_stable[2]    = { 0u, 0u };   /* 已确认稳定，1 = 按下 */
static uint32_t s_t_change[2]  = { 0u, 0u };   /* 原始电平变化时刻 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
uint16_t Servo_AngleToCCR(float angle);
void     Servo_SetCCR(uint16_t ccr);
void     Servo_SetAngle(float angle);
void     Servo_Start(void);
void     Key_Init(void);
uint8_t  Key_Scan(void);
void     MX_USART1_UART_Init(void);
void     Ui_Refresh(void);
void     Uart_Report(void);
void     App_Apply(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* printf 重定向：syscalls.c 里的 _write 是 weak，这里强定义覆盖掉 */
int _write(int file, char *ptr, int len)
{
  (void)file;
  HAL_UART_Transmit(&huart1, (uint8_t *)ptr, (uint16_t)len, 100u);
  return len;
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
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  /* PB3/PB4 复位后是 JTAG 的 JTDO/NJTRST，不关 JTAG 这两脚点不亮屏（SWD 不受影响） */
  __HAL_AFIO_REMAP_SWJ_NOJTAG();

  MX_USART1_UART_Init();
  OLED_Init();
  Key_Init();
  Servo_Start();            /* 先把 CCR 设成中位，再开 PWM */

  s_target  = SEQ[0];
  s_seq_idx = 1u;
  s_t_step  = HAL_GetTick();
  s_t_key   = s_t_step;
  App_Apply();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t  evt = Key_Scan();
    uint32_t now = HAL_GetTick();

    if ((evt & (KEY_EVT_PLUS | KEY_EVT_MINUS)) != 0u)
    {
      /* ---- 进阶 A：按键手动，±15°，限幅 0~180 ---- */
      int32_t t = (int32_t)s_target;

      if ((evt & KEY_EVT_PLUS) != 0u)
      {
        t += (int32_t)KEY_STEP_DEG;
      }
      if ((evt & KEY_EVT_MINUS) != 0u)
      {
        t -= (int32_t)KEY_STEP_DEG;
      }
      if (t < 0)
      {
        t = 0;
      }
      if (t > 180)
      {
        t = 180;
      }

      s_target = (uint8_t)t;
      s_manual = 1u;
      s_t_key  = now;
      App_Apply();
    }
    else if (s_manual != 0u)
    {
      /* 手动模式下 5 秒不按，回到自动序列 */
      if ((now - s_t_key) >= SEQ_HOLD_MS)
      {
        s_manual  = 0u;
        s_seq_idx = 0u;
        s_t_step  = now;
        Ui_Refresh();
        Uart_Report();
      }
    }
    else
    {
      /* ---- 必做：非阻塞 1 秒节奏，0→45→90→135→180 循环 ---- */
      if ((now - s_t_step) >= SEQ_STEP_MS)
      {
        s_target  = SEQ[s_seq_idx];
        s_seq_idx = (uint8_t)((s_seq_idx + 1u) % SEQ_NUM);
        s_t_step  = now;
        App_Apply();
      }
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
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ========================= 舵机：角度换算 ========================= */
uint16_t Servo_AngleToCCR(float angle)
{
  float    width_us;
  uint16_t ccr;

  /* 第一层：角度限幅，两端各留 2°，别顶机械限位 */
  if (angle < SERVO_ANGLE_MIN)
  {
    angle = SERVO_ANGLE_MIN;
  }
  if (angle > SERVO_ANGLE_MAX)
  {
    angle = SERVO_ANGLE_MAX;
  }

  /* 1 个计数 = 1us → CCR 数值就是脉宽微秒数 */
  width_us = 500.0f + angle * (2000.0f / 180.0f);
  ccr      = (uint16_t)(width_us + 0.5f);       /* +0.5 → 四舍五入 */

  /* 第二层：CCR 兜底限幅，换只行程更窄的舵机也安全 */
  if (ccr < SERVO_CCR_MIN)
  {
    ccr = SERVO_CCR_MIN;
  }
  if (ccr > SERVO_CCR_MAX)
  {
    ccr = SERVO_CCR_MAX;
  }

  return ccr;
}

void Servo_SetCCR(uint16_t ccr)
{
  if (ccr < SERVO_CCR_MIN)
  {
    ccr = SERVO_CCR_MIN;
  }
  if (ccr > SERVO_CCR_MAX)
  {
    ccr = SERVO_CCR_MAX;
  }

  s_ccr = ccr;
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, ccr);
}

void Servo_SetAngle(float angle)
{
  Servo_SetCCR(Servo_AngleToCCR(angle));
}

/* 先设中位再开 PWM，避免上电瞬间打到某个极端位置 */
void Servo_Start(void)
{
  Servo_SetCCR(SERVO_CCR_MID);
  (void)HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);   /* 少了这句 PA0 永远没波形 */
}

/* ========================= 按键（PA8 / PB10） ========================= */
void Key_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;

  g.Pin = GPIO_PIN_8;              /* PA8：+15° */
  HAL_GPIO_Init(GPIOA, &g);

  g.Pin = GPIO_PIN_10;             /* PB10：-15° */
  HAL_GPIO_Init(GPIOB, &g);
}

/* 时间窗口消抖：电平变了先记时刻，稳定满 20ms 才认，只在按下沿返回 1 */
static uint8_t Key_Poll(uint8_t idx, GPIO_TypeDef *port, uint16_t pin, uint32_t now)
{
  uint8_t raw = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) ? 1u : 0u;

  if (raw != s_raw_last[idx])
  {
    s_raw_last[idx] = raw;
    s_t_change[idx] = now;
    return 0u;
  }

  if ((raw != s_stable[idx]) && ((now - s_t_change[idx]) >= KEY_DEBOUNCE_MS))
  {
    s_stable[idx] = raw;
    return s_stable[idx];
  }

  return 0u;
}

uint8_t Key_Scan(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t  evt = KEY_EVT_NONE;

  if (Key_Poll(0u, GPIOA, GPIO_PIN_8, now) != 0u)
  {
    evt |= KEY_EVT_PLUS;
  }
  if (Key_Poll(1u, GPIOB, GPIO_PIN_10, now) != 0u)
  {
    evt |= KEY_EVT_MINUS;
  }

  return evt;
}

/* ========================= 串口（PA9 / PA10） ========================= */
void MX_USART1_UART_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  g.Pin   = GPIO_PIN_9;
  g.Mode  = GPIO_MODE_AF_PP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &g);

  g.Pin  = GPIO_PIN_10;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &g);

  huart1.Instance          = USART1;
  huart1.Init.BaudRate     = 115200;
  huart1.Init.WordLength   = UART_WORDLENGTH_8B;
  huart1.Init.StopBits     = UART_STOPBITS_1;
  huart1.Init.Parity       = UART_PARITY_NONE;
  huart1.Init.Mode         = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  (void)HAL_UART_Init(&huart1);
}

/* ========================= 显示 / 打印 / 统一入口 ========================= */

/* 角度变了才动舵机、刷屏、打印，避免软件 I2C 把屏刷成"闪烁" */
void App_Apply(void)
{
  if (s_target == s_last_shown)
  {
    return;
  }
  s_last_shown = s_target;

  Servo_SetAngle((float)s_target);
  Ui_Refresh();
  Uart_Report();
}

/* OLED 四行（8x16 字库，一行 16 字，列号从 1 开始） */
void Ui_Refresh(void)
{
  /* 第 1 行：TARGET: 090 DEG */
  OLED_ShowString(1, 1, "TARGET:");
  OLED_ShowNum(1, 9, (uint32_t)s_target, 3);
  OLED_ShowString(1, 13, "DEG");

  /* 第 2 行：CCR: 1500 US（1 计数 = 1us，CCR 数值就是脉宽微秒数） */
  OLED_ShowString(2, 1, "CCR:");
  OLED_ShowNum(2, 6, (uint32_t)s_ccr, 4);
  OLED_ShowString(2, 11, "US");

  /* 第 3 行：PULSE:1.500 MS，拆成整数.三位小数，避开浮点打印 */
  OLED_ShowString(3, 1, "PULSE:");
  OLED_ShowNum(3, 7, (uint32_t)(s_ccr / 1000u), 1);
  OLED_ShowString(3, 8, ".");
  OLED_ShowNum(3, 9, (uint32_t)(s_ccr % 1000u), 3);
  OLED_ShowString(3, 13, "MS");

  /* 第 4 行：MODE。MANUAL 是 6 字、AUTO 只有 4 字，短的用空格补齐，
     否则从 MANUAL 切回 AUTO 会在右边留下 "AL" 两个残字 */
  OLED_ShowString(4, 1, "MODE:");
  OLED_ShowString(4, 7, (s_manual != 0u) ? "MANUAL" : "AUTO  ");
}

/* 串口每行一条，和屏幕一一对应 */
void Uart_Report(void)
{
  printf("Target=%3u  CCR=%4u  Pulse=%u.%03ums  Mode=%s\r\n",
         (unsigned)s_target,
         (unsigned)s_ccr,
         (unsigned)(s_ccr / 1000u),
         (unsigned)(s_ccr % 1000u),
         (s_manual != 0u) ? "MANUAL" : "AUTO");
}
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
