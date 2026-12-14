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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "terminal.h"
#include "FDC1004.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MEASUREMENT_TIMEOUT_MS 50
#define MEASUREMENT_PERIOD_MS 4000 // measure this long and keep the highest value
#define CONVERSION_FACTOR 1000.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CRC_HandleTypeDef hcrc;

I2C_HandleTypeDef hi2c1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CRC_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef MeasureSingle(FDC_MEASX measurement, float *capacitance_pF);
static HAL_StatusTypeDef MeasureCapacitance(FDC_MEASX measurement, float *capacitance_pF, FDC_Saturation *saturation);
static const char *SaturationText(FDC_Saturation saturation);
static void PrintHelp(void);
static float ConversionToPromille(float difference);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// Triggers one measurement, waits until it is done and reads the result
static HAL_StatusTypeDef MeasureSingle(FDC_MEASX measurement, float *capacitance_pF)
{
  HAL_StatusTypeDef status = FDCTriggerMeasurement(measurement);
  if (status != HAL_OK)
  {
    return status;
  }

  bool completed = false;
  uint32_t start = HAL_GetTick();
  while (!completed)
  {
    if (HAL_GetTick() - start > MEASUREMENT_TIMEOUT_MS)
    {
      return HAL_TIMEOUT; // sensor did not finish, never hang
    }

    HAL_Delay(1);
    status = FDCGetMeasurementStatus(measurement, &completed);
    if (status != HAL_OK)
    {
      return status;
    }
  }

  return FDCGetCapacitance(measurement, capacitance_pF);
}

// Measures back-to-back for MEASUREMENT_PERIOD_MS and returns the highest value
// saturation reports if any sample in the period hit the edge of the measurement range
static HAL_StatusTypeDef MeasureCapacitance(FDC_MEASX measurement, float *capacitance_pF, FDC_Saturation *saturation)
{
  float highest = 0.0f;
  bool first = true;
  *saturation = FDC_NOT_SATURATED;

  Terminal_Print("Start blowing for %d s...\r\n", MEASUREMENT_PERIOD_MS / 1000);
  uint32_t start = HAL_GetTick();

  while (HAL_GetTick() - start < MEASUREMENT_PERIOD_MS)
  {
    float sample = 0.0f;
    HAL_StatusTypeDef status = MeasureSingle(measurement, &sample);
    if (status != HAL_OK) // stop if measurement failed, never hang
    {
      return status;
    }

    FDC_Saturation sampleSaturation = FDCGetSaturation(measurement);
    if (sampleSaturation != FDC_NOT_SATURATED)
    {
      *saturation = sampleSaturation;
    }

    if (first || sample > highest)
    {
      highest = sample;
      first = false;
    }
  }

  Terminal_Print("Measurement ended, you can stop blowing\r\n");

  *capacitance_pF = highest;
  return HAL_OK;
}

// Text appended to a measurement result to show if it is saturated
static const char *SaturationText(FDC_Saturation saturation)
{
  switch (saturation)
  {
  case FDC_SATURATED_HIGH:
    return " (SATURATED HIGH, value not valid, raise CAPDAC)";
  case FDC_SATURATED_LOW:
    return " (SATURATED LOW, value not valid, lower CAPDAC)";
  default:
    return " (not saturated)";
  }
}

// Prints the list of available commands
static void PrintHelp(void)
{
  Terminal_Print("Commands (x = measurement 1-4):\r\n");
  Terminal_Print("  bx  measure baseline\r\n");
  Terminal_Print("  cx  measure control, show results, then clear bx and cx\r\n");
  Terminal_Print("  dx  delete measurement bx and cx\r\n");
  Terminal_Print("  s   show sensor status and baseline status\r\n");
  Terminal_Print("  r   raw scan: CIN1-4 at CAPDAC 0 and 31\r\n");
  Terminal_Print("  h   show this help\r\n");
}

static float ConversionToPromille(float difference)
{
  // Convert the difference to promille (‰)
  return difference * CONVERSION_FACTOR;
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
  MX_CRC_Init();
  MX_I2C1_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  Terminal_Init();
  HAL_StatusTypeDef fdcInitStatus = FDCInit();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  char cmd = '0';
  uint8_t value = 0;

  uint8_t baseline_set[4] = {0};
  float baselines[4] = {0};
  float controls[4] = {0};

  while (1)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET); // turn on LED to indicate that the program is running
    // show the help as soon as the PC opens the COM port
    if (Terminal_PortOpened())
    {
      PrintHelp();
    }

    if (Terminal_GetCommand(&cmd, &value))
    {
      bool valueCmd = (cmd == 'b' || cmd == 'c' || cmd == 'd');

      if (valueCmd && (value < 1 || value > 4))
      {
        Terminal_Print("Invalid value: %d, value must be between 1 and 4\r\n", value);
      }
      else
      {
        switch (cmd)
        {
        case 'h':
          // help
          PrintHelp();
          break;

        case 's':
          // status
          if (fdcInitStatus == HAL_OK)
          {
            Terminal_Print("Sensor: OK\r\n");
          }
          else
          {
            Terminal_Print("Sensor: init failed (status %d)\r\n", fdcInitStatus);
          }

          for (uint8_t i = 0; i < 4; i++)
          {
            if (baseline_set[i])
            {
              Terminal_Print("MEAS_%d baseline: %.5f pF\r\n", i + 1, baselines[i]);
            }
            else
            {
              Terminal_Print("MEAS_%d baseline: not set\r\n", i + 1);
            }
          }
          break;

        case 'b':
        {
          // measure baseline
          if (baseline_set[value - 1])
          {
            Terminal_Print("Baseline for MEAS_%d already set: %.5f pF\r\n", value, baselines[value - 1]);
            Terminal_Print("If you want to update it, please delete the existing baseline first using command 'b%d'\r\n", value);
            break;
          }

          float capacitance_pF = 0.0f;
          FDC_Saturation saturation = FDC_NOT_SATURATED;
          HAL_StatusTypeDef status = MeasureCapacitance((FDC_MEASX)value, &capacitance_pF, &saturation);
          if (status == HAL_OK)
          {
            baselines[value - 1] = capacitance_pF;
            baseline_set[value - 1] = 1;
            Terminal_Print("Baseline for MEAS_%d: %.5f pF%s\r\n", value, baselines[value - 1], SaturationText(saturation));
          }
          else
          {
            Terminal_Print("Error measuring baseline: %d\r\n", status);
          }
          break;
        }

        case 'c':
        {
          // measure control and show results
          // Can only do control measurement if baseline is set
          if (baseline_set[value - 1])
          {
            // measure control
            float capacitance_pF = 0.0f;
            FDC_Saturation saturation = FDC_NOT_SATURATED;
            HAL_StatusTypeDef status = MeasureCapacitance((FDC_MEASX)value, &capacitance_pF, &saturation);
            if (status == HAL_OK)
            {
              controls[value - 1] = capacitance_pF;
              Terminal_Print("Control for MEAS_%d: %.5f pF%s\r\n", value, controls[value - 1], SaturationText(saturation));

              float difference = controls[value - 1] - baselines[value - 1];
              Terminal_Print("Difference for MEAS_%d: %.5f pF\r\n", value, difference);
              float promille = ConversionToPromille(difference);
              Terminal_Print("Promille for MEAS_%d: %.5f promille\r\n", value, promille);

              // test done: clear baseline and control for the next test
              baselines[value - 1] = 0.0f;
              baseline_set[value - 1] = 0;
              controls[value - 1] = 0.0f;
            }
            else
            {
              Terminal_Print("Error measuring control: %d\r\n", status);
            }
          }
          else
          {
            Terminal_Print("Baseline for MEAS_%d not set yet\r\n", value);
          }
          break;
        }

        case 'r':
        {
          // raw scan of every input, uses MEAS_1 temporarily and restores the default config afterwards
          const uint8_t capdacs[2] = {0, 31};
          for (uint8_t input = 0; input < 4; input++)
          {
            for (uint8_t i = 0; i < 2; i++)
            {
              float capacitance_pF = 0.0f;
              HAL_StatusTypeDef status = FDCConfigureSingleEnded(MEAS_1, input, capdacs[i]);
              if (status == HAL_OK)
              {
                status = MeasureSingle(MEAS_1, &capacitance_pF);
              }

              if (status != HAL_OK)
              {
                Terminal_Print("CIN%d CAPDAC %2d: error %d\r\n", input + 1, capdacs[i], status);
              }
              else
              {
                Terminal_Print("CIN%d CAPDAC %2d: %.3f pF%s\r\n", input + 1, capdacs[i], capacitance_pF,
                               SaturationText(FDCGetSaturation(MEAS_1)));
              }
            }
          }
          fdcInitStatus = FDCInit();
          break;
        }

        case 'd':
          // delete baseline (and control, just to be sure)
          baselines[value - 1] = 0.0f;
          baseline_set[value - 1] = 0;
          controls[value - 1] = 0.0f;
          Terminal_Print("Baseline and control for MEAS_%d deleted\r\n", value);
          break;
        default:
          // unknown command
          Terminal_Print("Unknown command: %c, type 'h' for help\r\n", cmd);
          break;
        }
      }
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL3;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
 * @brief CRC Initialization Function
 * @param None
 * @retval None
 */
static void MX_CRC_Init(void)
{

  /* USER CODE BEGIN CRC_Init 0 */

  /* USER CODE END CRC_Init 0 */

  /* USER CODE BEGIN CRC_Init 1 */

  /* USER CODE END CRC_Init 1 */
  hcrc.Instance = CRC;
  if (HAL_CRC_Init(&hcrc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CRC_Init 2 */

  /* USER CODE END CRC_Init 2 */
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
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA3 PA4 PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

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

  // fast-blink the LED on PA3 so a startup error is visible (may be called before MX_GPIO_Init)
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  while (1)
  {
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_3);
    for (volatile uint32_t i = 0; i < 100000; i++)
    {
      // busy wait, SysTick is disabled here
    }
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
