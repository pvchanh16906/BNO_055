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
#include <stdint.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bno055_test.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Delay between polling iterations, in addition to the I2C transfer time. */
#define BNO055_POLL_DELAY_MS 10U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

/* USER CODE BEGIN PV */

/* Live Watch result. data_count gives the number of usable bytes in data. */
volatile HAL_StatusTypeDef bno055_init_status = HAL_BUSY;
volatile uint8_t data[BNO055_TEST_BUFFER_SIZE];
volatile uint8_t data_count;
volatile uint8_t valid_axes; /* Bits 0, 1 and 2 indicate available X, Y and Z data. */
volatile uint16_t firmware_version;
volatile bool firmware_valid;
volatile int16_t rawx, rawy, rawz;
volatile float ax, ay, az; /* Acceleration in m/s^2. */
volatile bool stationary_check_enabled;
volatile uint32_t suspicious_data_count;
#if DEBUG_MODE
/* UINT16_MAX means that no test has run yet. */
volatile uint16_t active_testmode = UINT16_MAX;
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void InvalidateBNO055Sample(void)
{
  data_count = 0;
  valid_axes = 0;
  firmware_valid = false;
}

static void PollBNO055(void)
{
  if (bno055_init_status != HAL_OK)
  {
    return;
  }

  uint8_t bytes[BNO055_TEST_BUFFER_SIZE];
#if DEBUG_MODE
  /* Use one debugger selection for the entire polling iteration. */
  const uint8_t selected_test = testmode;
  if (active_testmode != selected_test)
  {
    /* Start each test with fresh counters and invalidate the old result. */
    InvalidateBNO055Sample();
    BNO055_ResetI2CDiagnostics();
    suspicious_data_count = 0;
    active_testmode = selected_test;
  }
  const BNO055_TestResult result = BNO055_RunTest(&hi2c1, selected_test, bytes);
#else
  BNO055_TestResult result = {0};
  if (BNO055_ReadAccelerometer(&hi2c1, bytes) == HAL_OK)
  {
    result.byte_count = BNO055_ACC_BYTE_COUNT;
    result.valid_axes = BNO055_AXES_XYZ;
  }
#endif

  /* Keep the previous result visible until its replacement is ready. */
  InvalidateBNO055Sample();
  for (uint8_t i = 0; i < sizeof(data); ++i)
  {
    data[i] = i < result.byte_count ? bytes[i] : 0;
  }

  const bool has_xyz = result.valid_axes == BNO055_AXES_XYZ;
  const bool has_z = (result.valid_axes & BNO055_AXIS_Z) != 0;
  /* A Z-only test puts Z at byte 0. An XYZ read puts it at byte 4. */
  rawx = has_xyz ? BNO055_DecodeAxis(&bytes[0]) : 0;
  rawy = has_xyz ? BNO055_DecodeAxis(&bytes[2]) : 0;
  rawz = has_z ? BNO055_DecodeAxis(&bytes[has_xyz ? 4 : 0]) : 0;
  ax = BNO055_AccelerationToMps2(rawx);
  ay = BNO055_AccelerationToMps2(rawy);
  az = BNO055_AccelerationToMps2(rawz);

  /* Enable only for a stationary sensor with a vertical Z axis.
   * This flags unusual samples for inspection and keeps the received bytes. */
  if (stationary_check_enabled && has_z)
  {
    float z = az;
    float magnitude = z < 0.0f ? -z : z;
    if (magnitude < 7.0f || magnitude > 12.0f)
    {
      ++suspicious_data_count;
    }
  }

  /* Publish the validity markers after updating the data they describe. */
  firmware_version = result.firmware_version;
  firmware_valid = result.firmware_valid;
  valid_axes = result.valid_axes;
  data_count = result.byte_count;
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
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  /* Use ACCMAG so the accelerometer and magnetometer are active. */
  bno055_init_status = BNO055_Init(&hi2c1, BNO055_MODE_ACCMAG);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    PollBNO055();
    HAL_Delay(BNO055_POLL_DELAY_MS);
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
