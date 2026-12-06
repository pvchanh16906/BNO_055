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
#include <stdbool.h>
#include "bno055.h"
#if DEBUG_MODE
#include "bno055_test.h"
#endif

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
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

volatile HAL_StatusTypeDef bno055_init_status = HAL_BUSY;
#if DEBUG_MODE
static volatile uint32_t bno055_timer_ticks;
#else
enum
{
  IMU_GYRO_OFFSET = BNO055_REG_GYR_X_LSB - BNO055_REG_ACC_X_LSB,
  IMU_BURST_SIZE = IMU_GYRO_OFFSET + BNO055_GYRO_BYTE_COUNT,
  IMU_READ_TIMEOUT_MS = 30,
  IMU_IDLE_BUSY_TIMEOUT_MS = 30
};

typedef enum
{
  IMU_IDLE,
  IMU_READING,
  IMU_RECOVERY_PENDING
} ImuAcquisitionState;

static uint8_t imu_rx_buffer[IMU_BURST_SIZE];
static uint32_t imu_started_ms;
static uint32_t imu_idle_busy_since_ms;
static bool imu_idle_busy_tracking;
static volatile ImuAcquisitionState imu_state;
volatile uint32_t imu_sample_count, imu_skipped_ticks, imu_timeout_count;

/* Keep the last complete values visible. Zero counts mark a failed read. */
volatile uint8_t data[BNO055_ACC_BYTE_COUNT];
volatile uint8_t data_count;
volatile int16_t rawx, rawy, rawz;
volatile float ax, ay, az; /* Acceleration in m/s^2. */

volatile uint8_t gyro_data_count;
volatile int16_t raw_wx, raw_wy, raw_wz;
volatile float wx, wy, wz; /* Angular velocity in degrees/s. */
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if !DEBUG_MODE
static void FailImuRead(HAL_StatusTypeDef status, uint32_t error_code)
{
  data_count = 0;
  gyro_data_count = 0;
  BNO055_RecordI2CResult(status, error_code);
  imu_state = status == HAL_TIMEOUT || HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY
                ? IMU_RECOVERY_PENDING : IMU_IDLE;
}

static void RecoverImuI2C(void)
{
  /* Quiesce the timed-out transaction before allowing TIM1 to reuse the buffer. */
  HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
  HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
  if (HAL_I2C_DeInit(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
  HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
  MX_I2C1_Init();
  imu_state = IMU_IDLE;
}
#endif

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
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
#if DEBUG_MODE
  uint32_t last_sample_tick = 0;
#endif
  /* Enable the accelerometer and gyroscope in non-fusion mode. */
  bno055_init_status = BNO055_Init(&hi2c1, BNO055_MODE_ACCGYRO);
  if (bno055_init_status == HAL_OK)
  {
    /* Discard the update flag set while loading the timer prescaler. */
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim1) != HAL_OK)
    {
      Error_Handler();
    }
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#if DEBUG_MODE
    const uint32_t sample_tick = bno055_timer_ticks;
    if (sample_tick != last_sample_tick)
    {
      /* Coalesce elapsed ticks into one read and keep blocking I2C in main. */
      last_sample_tick = sample_tick;
      BNO055_RunTest(&hi2c1);
    }
#else
    if (imu_state == IMU_RECOVERY_PENDING)
    {
      RecoverImuI2C();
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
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
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_OC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */
  /* TIM1 runs at 64 MHz. Divide by 6400 and count 100 ticks per update (10 ms). */
  __HAL_TIM_SET_PRESCALER(&htim1, 6399U);
  __HAL_TIM_SET_AUTORELOAD(&htim1, 99U);
  if (HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE END TIM1_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim != &htim1)
  {
    return;
  }

#if DEBUG_MODE
  ++bno055_timer_ticks;
#else
  if (imu_state != IMU_IDLE || HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY ||
      __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY))
  {
    ++imu_skipped_ticks;
    const uint32_t now = HAL_GetTick();
    if (imu_state == IMU_IDLE && !imu_idle_busy_tracking)
    {
      imu_idle_busy_since_ms = now;
      imu_idle_busy_tracking = true;
    }

    const bool read_timed_out = imu_state == IMU_READING &&
                                now - imu_started_ms >= IMU_READ_TIMEOUT_MS;
    const bool idle_timed_out = imu_state == IMU_IDLE &&
                                now - imu_idle_busy_since_ms >= IMU_IDLE_BUSY_TIMEOUT_MS;
    if (read_timed_out || idle_timed_out)
    {
      imu_idle_busy_tracking = false;
      ++imu_timeout_count;
      FailImuRead(HAL_TIMEOUT, HAL_I2C_GetError(&hi2c1) | HAL_I2C_ERROR_TIMEOUT);
    }
    return;
  }

  /* The F1 HAL checks BUSY in a loop. Enter it only with an idle bus. */
  imu_idle_busy_tracking = false;
  imu_started_ms = HAL_GetTick();
  imu_state = IMU_READING;
  HAL_StatusTypeDef status = BNO055_ReadRegistersIT(&hi2c1, BNO055_REG_ACC_X_LSB,
                                                  imu_rx_buffer, sizeof(imu_rx_buffer));
  if (status != HAL_OK)
  {
    FailImuRead(status, HAL_I2C_GetError(&hi2c1));
  }
#endif
}

#if !DEBUG_MODE
/* TIM1 and I2C use the same preemption priority, so the callbacks cannot nest. */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c != &hi2c1 || imu_state != IMU_READING)
  {
    return;
  }

  data_count = 0;
  gyro_data_count = 0;
  for (uint8_t i = 0; i < sizeof(data); ++i)
  {
    data[i] = imu_rx_buffer[i];
  }
  rawx = BNO055_DecodeAxis(&imu_rx_buffer[0]);
  rawy = BNO055_DecodeAxis(&imu_rx_buffer[2]);
  rawz = BNO055_DecodeAxis(&imu_rx_buffer[4]);
  ax = BNO055_AccelerationToMps2(rawx);
  ay = BNO055_AccelerationToMps2(rawy);
  az = BNO055_AccelerationToMps2(rawz);

  /* Bytes between the accelerometer and gyroscope belong to the magnetometer. */
  const uint8_t *gyro = &imu_rx_buffer[IMU_GYRO_OFFSET];
  raw_wx = BNO055_DecodeAxis(&gyro[0]);
  raw_wy = BNO055_DecodeAxis(&gyro[2]);
  raw_wz = BNO055_DecodeAxis(&gyro[4]);
  wx = BNO055_AngularVelocityToDps(raw_wx);
  wy = BNO055_AngularVelocityToDps(raw_wy);
  wz = BNO055_AngularVelocityToDps(raw_wz);

  data_count = BNO055_ACC_BYTE_COUNT;
  gyro_data_count = BNO055_GYRO_BYTE_COUNT;
  ++imu_sample_count;
  BNO055_RecordI2CResult(HAL_OK, HAL_I2C_ERROR_NONE);
  imu_state = IMU_IDLE;
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c == &hi2c1 && imu_state == IMU_READING)
  {
    FailImuRead(HAL_ERROR, HAL_I2C_GetError(hi2c));
  }
}
#endif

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
