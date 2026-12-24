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
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct __attribute__((packed)) {
    uint8_t  sync0, sync1;      /* 0xAA 0x55 */
    uint32_t sample_idx;
    uint32_t t_us;
    int16_t  ax, ay, az, gx, gy, gz;
    uint16_t i_adc;
    uint8_t  duty_pct;
    uint8_t  flags;             /* bit0 = dropped sample, bit1 = overcurrent */
    uint8_t  chk;               /* XOR of bytes 2..25 */
} Pkt;
_Static_assert(sizeof(Pkt) == 27, "packet must be 27 bytes");

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MPU_ADDR        (0x68 << 1)
#define REG_SMPLRT_DIV  0x19
#define REG_CONFIG      0x1A
#define REG_GYRO_CFG    0x1B
#define REG_ACCEL_CFG   0x1C
#define REG_ACCEL_CFG2  0x1D
#define REG_ACCEL_XOUT  0x3B
#define REG_SIG_RESET   0x68
#define REG_PWR_MGMT_1  0x6B
#define REG_WHO_AM_I    0x75

/* Accel low-pass (MPU-6500 ACCEL_CONFIG2): bits 2:0 = A_DLPF_CFG, bit 3 = ACCEL_FCHOICE_B (keep 0 so the filter is on).
 * Check the bandwidth for each value in the MPU-6500 datasheet before relying on it. */
#define ACCEL_DLPF_CFG  0x01
/* Gyro low-pass lives in CONFIG. Values 1..6 also give the 1 kHz internal rate. */
#define GYRO_DLPF_CFG   0x01

#define PKT_LEN         27
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_tx;

/* USER CODE BEGIN PV */
static volatile uint32_t ms_count    = 0;
static volatile uint8_t  tick_pending = 0;
static volatile uint32_t tick_overrun = 0;
static volatile uint8_t  streaming    = 0;
static volatile uint32_t sample_idx   = 0;
static uint8_t rx_byte;
static Pkt txpkt;

/* Accel filter presets: F0 bypass, F1 218 Hz, F2 99 Hz, F3 45 Hz (verify against datasheet) */
static const uint8_t F_TABLE[4] = { 0x08, 0x01, 0x02, 0x03 };
static volatile uint8_t f_pending    = 0xFF;   /* 0..3 = requested preset, 0xFF = none */
static volatile uint8_t query_pending = 0;
static uint8_t expect_f = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef mpu_write(uint8_t reg, uint8_t val);
static uint8_t  mpu_read1(uint8_t reg);
static uint32_t micros(void);
static void     mpu_init(void);
static void     uart_puts(const char *s);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void uart_puts(const char *s)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

static HAL_StatusTypeDef mpu_write(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 10);
}

static uint8_t mpu_read1(uint8_t reg)
{
    uint8_t v = 0xFF;
    HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 10);
    return v;
}

/* Microseconds since TIM2 started: ms_count * 1000 + counter (TIM2 runs at 1 MHz, wraps every 1 ms). */
static uint32_t micros(void)
{
    uint32_t m1, m2, c;
    do {
        m1 = ms_count;
        c  = TIM2->CNT;
        m2 = ms_count;
    } while (m1 != m2);
    return m1 * 1000u + c;
}

static void mpu_init(void)
{
    char m[96];
    uint8_t who = mpu_read1(REG_WHO_AM_I);

    mpu_write(REG_PWR_MGMT_1, 0x80);  HAL_Delay(100);   /* device reset */
    mpu_write(REG_SIG_RESET, 0x07);   HAL_Delay(100);   /* reset signal paths */
    mpu_write(REG_PWR_MGMT_1, 0x01);  HAL_Delay(10);    /* wake, clock = gyro X PLL */
    mpu_write(REG_SMPLRT_DIV, 0x00);                    /* 1 kHz when a gyro DLPF is on */
    mpu_write(REG_CONFIG, GYRO_DLPF_CFG);
    mpu_write(REG_GYRO_CFG, 0x00);                      /* +-250 dps */
    mpu_write(REG_ACCEL_CFG, 0x00);                     /* +-2 g */
    mpu_write(REG_ACCEL_CFG2, ACCEL_DLPF_CFG);

    snprintf(m, sizeof m, "BOOT who_am_i=0x%02X config=0x%02X accel_cfg2=0x%02X\r\n",
             who, mpu_read1(REG_CONFIG), mpu_read1(REG_ACCEL_CFG2));
    uart_puts(m);
}

static void print_cfg(void)
{
    char m[96];
    uint32_t t0 = HAL_GetTick();
    while (huart2.gState != HAL_UART_STATE_READY && HAL_GetTick() - t0 < 20) {}
    snprintf(m, sizeof m, "CFG who_am_i=0x%02X a_dlpf_cfg=0x%02X gyro_dlpf_cfg=0x%02X\r\n",
             mpu_read1(REG_WHO_AM_I), mpu_read1(REG_ACCEL_CFG2), mpu_read1(REG_CONFIG));
    uart_puts(m);
}

static void service_cmds(void)
{
    if (f_pending != 0xFF) {
        uint8_t f = f_pending;
        f_pending = 0xFF;
        if (streaming) {
            uart_puts("ERR stop first\r\n");
        } else {
            mpu_write(REG_ACCEL_CFG2, F_TABLE[f]);
            HAL_Delay(50);                     /* let the filter settle */
            print_cfg();
        }
    }
    if (query_pending) {
        query_pending = 0;
        print_cfg();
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
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  mpu_init();
   HAL_TIM_Base_Start_IT(&htim2);
   HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
   uart_puts("READY: send s to start, x to stop\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	    service_cmds();
	  if (!streaming || !tick_pending) continue;

	      uint32_t over;
	      __disable_irq();
	      tick_pending = 0;
	      over = tick_overrun;
	      tick_overrun = 0;
	      __enable_irq();

	      static uint8_t skipped = 0;
	      uint8_t  buf[14];
	      uint8_t  flags = 0;
	      int16_t  ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
	      uint32_t t = micros();

	      if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_ACCEL_XOUT, I2C_MEMADD_SIZE_8BIT, buf, 14, 5) == HAL_OK)
	      {
	          ax = (int16_t)((buf[0]  << 8) | buf[1]);
	          ay = (int16_t)((buf[2]  << 8) | buf[3]);
	          az = (int16_t)((buf[4]  << 8) | buf[5]);
	          /* buf[6..7] = temperature, skipped */
	          gx = (int16_t)((buf[8]  << 8) | buf[9]);
	          gy = (int16_t)((buf[10] << 8) | buf[11]);
	          gz = (int16_t)((buf[12] << 8) | buf[13]);
	      }
	      else
	      {
	          flags |= 0x01;                       /* read failed: counts as a dropped sample */
	      }
	      if (over || skipped) { flags |= 0x01; skipped = 0; }

	      if (huart2.gState == HAL_UART_STATE_READY)
	      {
	          txpkt.sync0 = 0xAA;  txpkt.sync1 = 0x55;
	          txpkt.sample_idx = sample_idx;
	          txpkt.t_us = t;
	          txpkt.ax = ax; txpkt.ay = ay; txpkt.az = az;
	          txpkt.gx = gx; txpkt.gy = gy; txpkt.gz = gz;
	          txpkt.i_adc = 0;                     /* TODO: current ADC */
	          txpkt.duty_pct = 0;                  /* TODO: PWM duty */
	          txpkt.flags = flags;

	          uint8_t *p = (uint8_t *)&txpkt;
	          uint8_t c = 0;
	          for (int i = 2; i < 26; i++) c ^= p[i];
	          txpkt.chk = c;

	          HAL_UART_Transmit_DMA(&huart2, p, PKT_LEN);
	      }
	      else
	      {
	          skipped = 1;                         /* previous transfer still busy: mark next packet */
	      }
	      sample_idx++;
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  hi2c1.Init.ClockSpeed = 400000;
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
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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
  huart2.Init.BaudRate = 921600;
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
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        ms_count++;
        if (tick_pending) tick_overrun++;    /* main loop missed the previous tick */
        tick_pending = 1;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        uint8_t b = rx_byte;
        if (expect_f && b >= '0' && b <= '3') {
            f_pending = b - '0';
            expect_f = 0;
        } else {
            expect_f = 0;
            if (b == 'F')      expect_f = 1;
            else if (b == 'q') query_pending = 1;
            else if (b == 's') {
                sample_idx = 0; tick_overrun = 0; tick_pending = 0; streaming = 1;
            }
            else if (b == 'x') streaming = 0;
        }
        HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    }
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
