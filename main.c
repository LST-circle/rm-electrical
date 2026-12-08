/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : iBUS 遥控协议解包 + 串口调试
  *
  * 接线：
  *   接收机 iA6B  B/VCC +  -> 5V
  *   接收机 iA6B  B/VCC -  -> G
  *   接收机 iA6B  CH4   S  -> PA3   (USART2_RX)
  *   CH340        RX       -> PA9   (USART1_TX)
  *   CH340        GND      -> G
  *
  * 串口助手：设备管理器里 CH340 的 COM 口，115200 8N1
  *
  * 说明：所有自定义代码都在 USER CODE 区内，
  *       在 CubeMX 里修改并重新 Generate Code 不会丢失。
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdint.h>
#include <stdarg.h>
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
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static volatile int16_t  g_ch[14];    /* 解出的通道（PPM，单位 us，1000~2000）*/
static volatile uint16_t g_ok;        /* 完整帧计数 */
static volatile uint16_t g_err;       /* 异常帧计数（备用）*/
static volatile uint32_t g_tick;      /* 最近一帧的时刻 */
static volatile uint32_t g_bytes;     /* 收到的边沿数（诊断用）*/
static volatile uint16_t s_last;      /* 上一次边沿的时间戳(us) */
static volatile uint8_t  s_idx;       /* 当前帧里的第几个通道 */
static volatile uint8_t  g_failsafe;  /* 1 = 遥控失联 */
static volatile int16_t  g_duty;      /* 当前 PWM 占空比 -1000~1000 */
static volatile int16_t  g_rpm;       /* 实测转速 */
static volatile int16_t  g_enc_raw;   /* 诊断：原始编码器增量 */
static uint16_t s_enc_last;           /* 上次编码器计数 */
static uint32_t t_print;              /* 打印计时 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* printf 重定向到 USART1（Keil：Options -> Target 勾 Use MicroLIB） */
int fputc(int ch, FILE *f)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 10);
  return ch;
}

/* 不依赖 MicroLIB 的打印函数：先格式化到缓冲区，再用 HAL 发出去。
   即使没勾 Use MicroLIB 也能正常输出。 */
static void dbg(const char *fmt, ...)
{
  char buf[128];
  va_list ap;
  int n;

  va_start(ap, fmt);
  n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (n > 0)
  {
    if (n > (int)sizeof(buf)) n = (int)sizeof(buf);
    HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, 20);   /* PA9 */
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, 20);   /* PA2（备用） */
  }
}

/* ================= PPM 解码 =================
   接收机 CH1 输出 PPM：每个通道用"上升沿到上升沿"的间隔表示，
   1000~2000us 对应通道最小值~最大值，帧尾有一个 >3ms 的同步间隔。

   接线：接收机 CH1 的 S  ->  PA0
*/
static void PPM_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();

  /* PA0：上升沿外部中断；下拉，防止信号线拔掉后悬空拾取噪声 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* TIM2：1 MHz 自由计数器，用来打时间戳 */
  TIM2->PSC = 7;              /* 8MHz / 8 = 1MHz，1 个计数 = 1us */
  TIM2->ARR = 0xFFFF;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CR1 = TIM_CR1_CEN;

  HAL_NVIC_SetPriority(EXTI0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}

/* PC13 板载 LED（低电平点亮），用来指示失联 */
static void LED_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  g.Pin   = GPIO_PIN_13;
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &g);

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);   /* 灭 */
}

/* 把 1000~2000us 归一化到 -1000~1000（整数，避免 printf 打浮点） */
static int norm_x1000(int16_t us)
{
  int v = ((int)us - 1500) * 2;      /* 1000->-1000, 1500->0, 2000->+1000 */

  if (v >  1000) v =  1000;
  if (v < -1000) v = -1000;
  if (v > -30 && v < 30) v = 0;      /* 3% 死区，消除摇杆回中漂移 */

  return v;
}

/* ================= 电机 + 编码器 =================
   TB6612： PWMA->PA6(TIM3_CH1)   AIN1->PA4   AIN2->PA5
   编码器： C1->PB6(TIM4_CH1)     C2->PB7(TIM4_CH2)
*/
#define ENC_COUNTS_PER_REV  1320   /* 11 线 x 4 倍频 x 30 减速比 */

static void MOTOR_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();

  /* PA6 = TIM3_CH1，复用推挽输出 PWM */
  gpio.Pin   = GPIO_PIN_6;
  gpio.Mode  = GPIO_MODE_AF_PP;
  gpio.Pull  = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &gpio);

  /* PA4 / PA5 = 方向控制 */
  gpio.Pin   = GPIO_PIN_4 | GPIO_PIN_5;
  gpio.Mode  = GPIO_MODE_OUTPUT_PP;
  gpio.Pull  = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &gpio);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);

  /* TIM3：1MHz 计数，ARR=999 -> 1kHz PWM */
  TIM3->PSC   = 7;
  TIM3->ARR   = 999;
  TIM3->CCR1  = 0;
  TIM3->CCMR1 = (6u << 4) | TIM_CCMR1_OC1PE;   /* PWM 模式 1 + 预装载 */
  TIM3->CCER |= TIM_CCER_CC1E;
  TIM3->CR1  |= TIM_CR1_ARPE;
  TIM3->EGR   = TIM_EGR_UG;
  TIM3->CR1  |= TIM_CR1_CEN;
}

static void ENCODER_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();

  gpio.Pin  = GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &gpio);

  TIM4->PSC   = 0;
  TIM4->ARR   = 0xFFFF;
  TIM4->CCMR1 = 0x0101;                       /* CC1S=01, CC2S=01 */
  TIM4->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC2P);
  TIM4->SMCR  = 0x0003;                       /* SMS=011：编码器模式 3（4 倍频）*/
  TIM4->CNT   = 0;
  TIM4->CR1  |= TIM_CR1_CEN;
}

/* duty: -1000 ~ +1000，正转 / 反转 / 停 */
static void MOTOR_SetDuty(int16_t duty)
{
  if (duty >  1000) duty =  1000;
  if (duty < -1000) duty = -1000;

  if (duty > 0)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
  }
  else if (duty < 0)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    duty = (int16_t)(-duty);
  }
  else
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);
  }

  TIM3->CCR1 = (uint16_t)duty;
  g_duty = duty;
}

/* 读编码器增量，换算成 rpm */
static int16_t ENCODER_Update(uint16_t dt_ms)
{
  uint16_t now = (uint16_t)TIM4->CNT;
  int16_t  d   = (int16_t)(now - s_enc_last);
  s_enc_last = now;

  if (dt_ms == 0) dt_ms = 1;

  g_enc_raw = d;                       /* 诊断：这段时间的原始计数 */

  /* rpm = d / 1320 * (60000 / dt_ms) */
  g_rpm = (int16_t)((int32_t)d * 60000 /
                    ((int32_t)ENC_COUNTS_PER_REV * (int32_t)dt_ms));
  return g_rpm;
}

/* ================= 舵机（任务 3） =================
   信号线 -> PA8（TIM1_CH1），50 Hz
   0.5 ms = 0°，1.5 ms = 90°，2.5 ms = 180°
*/
#define SERVO_TEST  0        /* 1 = 自动来回扫；0 = 遥控控制 */
#define SERVO_CAL   0        /* 1 = 脉宽标定扫描（找舵机极限） */
#define SERVO_MIN_US 500     /* 0 度对应脉宽（实测可转满 180°） */
#define SERVO_MAX_US 2500    /* 180 度对应脉宽 */

static void SERVO_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM1_CLK_ENABLE();

  gpio.Pin   = GPIO_PIN_8;
  gpio.Mode  = GPIO_MODE_AF_PP;
  gpio.Pull  = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &gpio);

  /* 8MHz / 8 = 1MHz，ARR=19999 -> 20ms（50Hz）*/
  TIM1->PSC   = 7;
  TIM1->ARR   = 19999;
  TIM1->CCR1  = 1500;                       /* 上电先给 90° */
  TIM1->CCMR1 = (6u << 4) | TIM_CCMR1_OC1PE;/* PWM 模式 1 */
  TIM1->CCER |= TIM_CCER_CC1E;
  TIM1->BDTR |= TIM_BDTR_MOE;               /* 高级定时器必须开主输出 */
  TIM1->CR1  |= TIM_CR1_ARPE;
  TIM1->EGR   = TIM_EGR_UG;
  TIM1->CR1  |= TIM_CR1_CEN;
}

/* 角度 0~180 -> 脉宽 500~2500 us */
static void SERVO_SetAngle(int16_t deg)
{
  int32_t us;

  if (deg < 0)   deg = 0;
  if (deg > 180) deg = 180;

  us = SERVO_MIN_US + (int32_t)deg * (SERVO_MAX_US - SERVO_MIN_US) / 180;
  TIM1->CCR1 = (uint16_t)us;
}

/* ================= PID 闭环 ================= */
#define TARGET_MAX_RPM  200     /* 满油门目标转速（受供电电压限制） */
#define STEP_TEST       0       /* 1 = 自动阶跃测试；0 = 遥控控制 */
#define KP_X100  200            /* Kp = 2.00 */
#define KI_X100  150            /* Ki = 1.50 */
#define KD_X100  10             /* Kd = 0.10 */
#define FF_DUTY_PER_RPM  45     /* 前馈：每 rpm 约 4.9 占空比（x10） */

static int32_t s_i_term;        /* 积分项，单位 0.1 占空比 */
static int32_t s_last_err;

static void PID_Reset(void)
{
  s_i_term   = 0;
  s_last_err = 0;
}

/* 返回占空比 0~1000 */
static int16_t PID_Update(int16_t target, int16_t actual, uint16_t dt_ms)
{
  int32_t err, p, dterm, out;

  if (dt_ms == 0) dt_ms = 1;

  err = (int32_t)target - (int32_t)actual;

  p = (KP_X100 * err) / 100;

  /* 积分以 0.1 占空比为单位累加，避免整数除成 0 */
  s_i_term += (KI_X100 * err * (int32_t)dt_ms) / (100 * 100);
  if (s_i_term > 8000) s_i_term = 8000;     /* 抗积分饱和：最多 800 */
  if (s_i_term < 0)    s_i_term = 0;

  dterm = (KD_X100 * (err - s_last_err) * 1000) / (100 * (int32_t)dt_ms);
  s_last_err = err;

  out = ((int32_t)target * FF_DUTY_PER_RPM) / 10 + p + (s_i_term / 10) + dterm;
  if (out > 1000) out = 1000;
  if (out < 0)    out = 0;

  return (int16_t)out;
}

/* 每个上升沿进一次 */
void EXTI0_IRQHandler(void)
{
  uint16_t now, d;

  if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_0) == RESET) return;
  __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_0);

  now = (uint16_t)TIM2->CNT;
  d   = (uint16_t)(now - s_last);    /* 两次上升沿的间隔(us) */
  s_last = now;
  g_bytes++;                          /* 边沿计数，诊断用 */

  if (d > 3000u)                      /* 帧同步：间隔超过 3ms */
  {
    s_idx = 0;
  }
  else if (d < 600u)                  /* 帧首的短脉冲，不是通道值，丢掉 */
  {
    /* 忽略 */
  }
  else if (s_idx < 14u)
  {
    g_ch[s_idx++] = (int16_t)d;       /* 这就是通道值(us) */
    if (s_idx == 6u)
    {
      g_ok++;                         /* 收满 6 个通道才算一帧有效 */
      g_tick = HAL_GetTick();         /* 只有有效帧才刷新"最后在线时间" */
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
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  PPM_Init();                                   /* PA0 输入捕获 + TIM2 时基 */
  LED_Init();                                   /* PC13 失联指示 */
  MOTOR_Init();                                 /* PA6 PWM + PA4/PA5 方向 */
  ENCODER_Init();                               /* PB6/PB7 编码器 */
  SERVO_Init();                                 /* PA8 舵机 50Hz */
  dbg("\r\n==== MOTOR + SERVO test start ====\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (HAL_GetTick() - t_print >= 100U)
    {
      uint32_t now = HAL_GetTick();
      uint16_t dt  = (uint16_t)(now - t_print);
      int16_t  duty, rpm;

      t_print = now;

      /* 失联判断：超过 100ms 没有新的一帧 */
      g_failsafe = (uint8_t)((now - g_tick) > 100U);

      if (g_failsafe)
      {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);      /* 失联：LED 闪 */
      }
      else
      {
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);  /* 正常：LED 灭 */
      }

      /* 油门（c3，1000~2000）映射成目标转速 */
      int16_t target = (int16_t)(((int32_t)(g_ch[2] - 1000) * TARGET_MAX_RPM) / 1000);
      if (target < 0)              target = 0;
      if (target > TARGET_MAX_RPM) target = TARGET_MAX_RPM;

#if STEP_TEST
      /* 自动阶跃测试：0 -> 100 -> 150 -> 200，每段 5 秒 */
      {
        uint32_t tt = HAL_GetTick() % 20000u;
        if      (tt <  2000u) target = 0;
        else if (tt <  7000u) target = 100;
        else if (tt < 12000u) target = 150;
        else                  target = 200;
      }
#endif

      rpm = ENCODER_Update(dt);

      if (g_failsafe || target == 0)
      {
        PID_Reset();
        duty = 0;
      }
      else
      {
        duty = PID_Update(target, rpm, dt);
      }

      MOTOR_SetDuty(duty);

      /* 舵机：右摇杆左右（c1）控制 0~180° */
      {
        int16_t ang;

#if SERVO_CAL
        /* 标定模式：脉宽 500 -> 2500 -> 500，20 秒一个来回 */
        {
          uint32_t tt = HAL_GetTick() % 40000u;
          uint16_t us;

          if (tt < 20000u) us = (uint16_t)(500u + (tt / 100u) * 10u);
          else             us = (uint16_t)(2500u - ((tt - 20000u) / 100u) * 10u);

          TIM1->CCR1 = us;
          ang = 0;
          dbg("cal us=%u fs=%u\r\n", us, (unsigned)g_failsafe);
        }
#else
#if SERVO_TEST
        /* 自动来回扫：0 -> 180 -> 0，周期 8 秒 */
        {
          uint32_t tt = HAL_GetTick() % 8000u;
          ang = (int16_t)((tt < 4000u) ? (tt * 180 / 4000)
                                       : ((8000u - tt) * 180 / 4000));
        }
#else
        ang = (int16_t)(((int32_t)(g_ch[0] - 1000) * 180) / 1000);
        if (ang < 0)   ang = 0;
        if (ang > 180) ang = 180;
#endif
        SERVO_SetAngle(ang);

        dbg("tgt=%d rpm=%d duty=%d fs=%u ang=%d\r\n",
            target, rpm, (int)g_duty, (unsigned)g_failsafe, ang);
#endif
      }
    }
  /* USER CODE END 3 */
  }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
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
  /* 打开 USART2 接收中断 */
  HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  /* USER CODE END USART2_Init 2 */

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
