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
TIM_HandleTypeDef htim2;
DMA_HandleTypeDef hdma_tim2_ch1;

/* USER CODE BEGIN PV */

volatile uint8_t tx_busy = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void DmaXferCompleteCallback(DMA_HandleTypeDef *hdma);
//static uint32_t Source[]={4, 8, 16, 24};
//static uint32_t Dest[20];

#define PWM_PERIOD   64U                 /* ARR + 1 */
#define SYMBOLS_PER_WORD 16U

//static const uint16_t duty_lut[4] = {
//    0,                  /* 00 -> 0%  */
//    PWM_PERIOD / 4,     /* 01 -> 25% */
//    PWM_PERIOD / 2,     /* 10 -> 50% */
//    PWM_PERIOD * 3 / 4  /* 11 -> 75% */
//};

// Note: This uses PWM mode 2 w/ inverted duty cycles
static const uint16_t duty_lut[5] = {
		PWM_PERIOD * 3 / 4,	// 25%  duty cycle, 0 bit
		PWM_PERIOD / 4,	    // 75%  duty cycle, 1 bit
		PWM_PERIOD / 2,		  // 50%  duty cycle, Controller stop bit
		PWM_PERIOD / 4,     // 75%  duty cycle, First Console stop bit
		0         					// 100% duty cycle, Second Console stop bit, IDLE bit
};

static uint8_t Source[] = { 0x01, 0x0F };   /* your bit pattern */
#define NUM_WORDS   256//(sizeof(Source) / sizeof(Source[0]))
#define NUM_SYMBOLS (NUM_WORDS * 8)//SYMBOLS_PER_WORD)
static uint16_t pwm_buf[256*8];

static void BuildPwmBuffer(uint8_t* src, uint8_t src_len) {
	// Truncate src_len so we can include the stop bits
	src_len = (src_len > 255) ? 255 : src_len;
	// uint16_t num_symbols = src_len * SYMBOLS_PER_WORD;

	// Fill DMA buffer with source
	for (uint32_t k = 0; k < src_len; k++) {
		uint8_t sym = src[k];//(src[k / SYMBOLS_PER_WORD] >> (2U * (k % SYMBOLS_PER_WORD))) & 0xFFU;
		for (uint8_t bit = 0; bit < 8; bit++) {
			pwm_buf[(8*k)+(7-bit)] = duty_lut[(sym >> bit) & 0x1];
		}
	}

	// Include Console stop bit
	pwm_buf[8*src_len] = duty_lut[3];


	// Fill Rest of buffer with secondary stop bits (0% duty cycle)
	for (uint8_t bit = 1; bit < 8; bit++) {
		pwm_buf[8*src_len+bit] = duty_lut[4];
	}
	// if (src_len < 256) {
  for (uint32_t k = src_len + 1; k < 256; k++) {
    for (uint8_t bit = 0; bit < 8; bit++) {
      pwm_buf[8*k+bit] = duty_lut[4];
    }
  }
	// }
}


// /*
//   This function is called when the DMA transfer is completed
// */
// void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim) {
//   if (htim->Instance == TIM2) {
//     // HAL_TIM_PWM_Stop_DMA(&htim2, TIM_CHANNEL_1);
//     __HAL_TIM_DISABLE_DMA(&htim2, TIM_DMA_CC1);
//     tx_busy = 0;
//   }
// }

/*
  This function is called to send a new string of PWM data once
*/
HAL_StatusTypeDef TransmitPWM(uint8_t* src, uint8_t src_len) {
  if (tx_busy) return HAL_BUSY;

  BuildPwmBuffer(src, src_len);
  tx_busy = 1;
  // HAL_StatusTypeDef ret = HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)pwm_buf, NUM_SYMBOLS);

  HAL_StatusTypeDef ret = HAL_DMA_Start_IT(&hdma_tim2_ch1,
                                           (uint32_t)pwm_buf,
                                           (uint32_t)&htim2.Instance->CCR1,
                                           NUM_SYMBOLS);
  if (ret != HAL_OK) {
    // Error_Handler();
    tx_busy = 0;
    return ret;
  }

    
  __HAL_TIM_ENABLE_DMA(&htim2, TIM_DMA_CC1);
  // __HAL_DMA_DISABLE_IT(&hdma_tim2_ch1, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);
  return ret;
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
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  // int i = 0;
//  if (HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, Source, 4) != HAL_OK) {
//	  Error_Handler();
//  }
//  __HAL_DMA_DISABLE_IT(&hdma_tim2_ch1, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);

  // BuildPwmBuffer(Source, 2);
  // if (HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)pwm_buf, NUM_SYMBOLS) != HAL_OK)
  //   Error_Handler();

  hdma_tim2_ch1.XferCpltCallback = DmaXferCompleteCallback;

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);   // CCR=0 in PWM2 => output always active (high)
  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
    Error_Handler();
  // __HAL_DMA_DISABLE_IT(&hdma_tim2_ch1, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);

//  __HAL_TIM_ENABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


    HAL_GPIO_TogglePin (GPIOB, GPIO_PIN_0);
    HAL_Delay(2000);
    TransmitPWM(Source, 2);

    // i = (i + 1) % 4;
    // if (i == 0) {
    //   Source[0] = 32;
    // } else {
    //   Source[0] = 0;
    // }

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLLMUL_3;
  RCC_OscInitStruct.PLL.PLLDIV = RCC_PLLDIV_3;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV16;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 63;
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
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = 16;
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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel4_5_6_7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_5_6_7_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_5_6_7_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void DmaXferCompleteCallback(DMA_HandleTypeDef *hdma)
{
  //Code will reach here if the Transfer completes
  __HAL_TIM_DISABLE_DMA(&htim2, TIM_DMA_CC1);  // stop CC1 DMA requests
  tx_busy = 0;                                  // CCR1 still holds the last word (0) -> line stays high
  __NOP();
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
