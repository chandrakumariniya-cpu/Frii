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
  * This software is licensed under terms that can valsbe found in the LICENSE file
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

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

// #define RX_SYMBOLS 1024

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef hlpuart1;

TIM_HandleTypeDef htim2;
DMA_HandleTypeDef hdma_tim2_ch2;

/* USER CODE BEGIN PV */


// static uint16_t rx_widths[RX_SYMBOLS];
// static uint8_t  rx_buf[RX_SYMBOLS / 8];
// static uint32_t rx_len;
volatile uint8_t rx_done;
volatile uint16_t rx_count;
// static uint32_t rx_words[RX_SYMBOLS / 16];


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// static void DecodeWidths(void)
// {
//   uint8_t controller_stop = 0;
//   uint8_t stop = 0;

//   for (uint32_t j = 0; j < RX_SYMBOLS / 8; j++)
//   {
//     uint8_t val = 0;
//     for (uint32_t k = 0; k < 8; k++) {
//       uint16_t w = rx_widths[8 * j + k];

      
      
//       if (w < 12 && controller_stop) // 100% (0% physical) duty cycle, ~0 ticks
//       {
//         stop = 1;
//         break;  
//       } 
//       else if (w < 24) val = val | (1 << k);      // 75% (25% physical) duty cycle, ~16 ticks
//       else if (w < 40) controller_stop = 1;       // 50% (50% physical) duty cycle, ~32 ticks
//       else if (w < 56) val = val;                 // 25% (75% physical) duty cycle, ~48 ticks
//       // else                                        // 0% (100% physical) duty cycle; check for stop
//       // {
//       //   stop = 1;      
//       //   cnt--;
//       //   break;
//       // }                        

      
//     }

//     if (stop != 0) break;
//     rx_len = j;
//     rx_buf[j] = val;
//   }


//   // Deassert rx_done
//   rx_done = 0;
// }

#define RX_SYMBOLS 1024
#define RX_BYTES   (RX_SYMBOLS / 8)
static uint16_t rx_widths[RX_SYMBOLS];
static uint8_t rx_bits[RX_SYMBOLS];
static uint8_t  rx_buf[RX_BYTES];
static uint32_t rx_len;


/*
  b = 0: 0 bit
  b = 1: 1 bit; Console stop
  b = 2: Controller stop
  b = 3: HIGH
  b = 4: LOW
*/
static void DiscreteWidths(void) {
  for (int i = 0; i < RX_SYMBOLS; i++) {
    uint16_t w = rx_widths[i];
    // if      (w < 12)  rx_bits[i] = 4;
    // else if (w < 24)  rx_bits[i] = 0;
    // else if (w < 40)  rx_bits[i] = 2;
    // else if (w < 56)  rx_bits[i] = 1;
    // else              rx_bits[i] = 3;
    if      (w < 12)  rx_bits[i] = 3;
    else if (w < 24)  rx_bits[i] = 1;
    else if (w < 40)  rx_bits[i] = 2;
    else if (w < 56)  rx_bits[i] = 0;
    else              rx_bits[i] = 4;
  }
}

/*
  Mode 0: Detect console stop bit
  Mode 1: Detect controller stop bit

  Errors
  0: success
  1: invalid stop bit input
  2: no stop bit in rx_widths
  3: # of contiguous data bits not divisible by 8 (not including the stop bit)
*/
static uint8_t DecodeWidths(uint8_t mode) 
{
  // Set stop bit
  uint8_t stop_bit = mode + 1;
  if (stop_bit > 2 || stop_bit < 1) return 1;

  DiscreteWidths();

  // Get start index
  uint16_t start_idx = 0;
  for (int i = 0; i < RX_SYMBOLS; i++) {
    if (rx_bits[i] < 2) {
      start_idx = i;
      break;
    }
  }
  rx_len = (rx_count - start_idx - 1) / 8;

  // Loop by byte
  for (uint16_t j = 0; j < RX_BYTES - ((start_idx+1)/8); j++) {
    uint16_t k = start_idx + (j * 8);
    uint8_t val = 0;
    
    // Loop by bit
    for (int i = k; i < (k+8); i++) {
      uint8_t bit = rx_bits[i];
      if (bit < 2) val = (uint8_t)((val << 1) | bit);

      // Return if stop bit followed by HIGH; also deassert rx_done
      else if (i > 0 && bit == 3 && rx_bits[i-1] == stop_bit) {
        rx_done = 0;
        if ((i-k) > 1) return 3;
        return 0;
      }
    }
    
    // Write byte
    rx_buf[j] = val;
    // rx_len = j + 1;
  }

  

  // No stop bit detected, deassert rx_done and return error
  rx_done = 0;
  return 2;

}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  // called once when the DMA buffer is full 
  rx_count = RX_SYMBOLS;
  rx_done = 1;
}



/* Writes the decimal representation of value into buf as a null-terminated
 * string. buf must hold at least 6 bytes. Returns the number of digits. */
uint8_t u16_to_dec(uint16_t value, uint8_t buf[6])
{
    uint8_t tmp[5];
    uint8_t n = 0;

    /* Extract digits in reverse order (least significant first) */
    do {
        tmp[n++] = (uint8_t)('0' + (value % 10));
        value /= 10;
    } while (value != 0);

    /* Copy them back in the correct order */
    for (uint8_t i = 0; i < n; i++) {
        buf[i] = tmp[n - 1 - i];
    }
    buf[n] = '\0';

    return n;
}

void u8_to_hex(uint8_t value, uint8_t buf[2])
{
    static const uint8_t digits[] = "0123456789ABCDEF";

    buf[0] = digits[value >> 4];     /* high nibble */
    buf[1] = digits[value & 0x0F];   /* low nibble  */
    // buf[2] = '\0';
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
  MX_LPUART1_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  __HAL_TIM_URS_ENABLE(&htim2);
  __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);

  char message0[] = "Joybus Input Received: 0x";
  int message0_len = strlen(message0);
  char message1[] = "\n";
  int message1_len = strlen(message1);
  char message2[] = "hi!! \n";
  int message2_len = strlen(message2);
  char message3[] = "ERROR \n";
  int message3_len = strlen(message3);
  char message4[] = ", ";
  int message4_len = strlen(message4);

  if (HAL_TIM_IC_Start(&htim2, TIM_CHANNEL_1) == HAL_ERROR) HAL_UART_Transmit(&hlpuart1, (uint8_t *)&message2, message2_len, 0xFFFF);
  if (HAL_TIM_IC_Start_DMA(&htim2, TIM_CHANNEL_2, (uint32_t *)rx_widths, RX_SYMBOLS) == HAL_ERROR) HAL_UART_Transmit(&hlpuart1, (uint8_t *)&message3, message3_len, 0xFFFF);





  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // HAL_GPIO_TogglePin (GPIOB, GPIO_PIN_0);
    // HAL_Delay (1000);
    // HAL_UART_Transmit(&hlpuart1, (uint8_t *)&message2, message2_len, 0xFFFF);
    
    uint8_t width_str[6];
    uint8_t hex_out[2];

    if (rx_done) 
    {
      

      uint8_t ret = DecodeWidths(0);
      u8_to_hex(ret, hex_out);
      HAL_UART_Transmit(&hlpuart1, (uint8_t *)&hex_out, 2, 0xFFFF);

      HAL_UART_Transmit(&hlpuart1, (uint8_t *)&message0, message0_len, 0xFFFF);

      for (uint32_t i = 0; i < rx_len; i++) {

  
        u8_to_hex(rx_buf[i], hex_out);
        // HAL_UART_Transmit(&hlpuart1, (uint8_t *) &width_str, u16_to_dec(rx_buf[i], width_str), 0xFFFF);
        HAL_UART_Transmit(&hlpuart1, (uint8_t *)&hex_out, 2, 0xFFFF);
        HAL_UART_Transmit(&hlpuart1, (uint8_t *)&message4, message4_len, 0xFFFF);
      }
      // for (uint32_t i = 0; i < rx_len; i++) {
      //   // uint8_t vals[] = {(rx_buf[i] >> 4) + 48, (rx_buf[i] % 16) + 48};
      //   u8_to_hex(rx_buf[i], hex_out);
      //   HAL_UART_Transmit(&hlpuart1, (uint8_t *) hex_out, 2, 0xFFFF);
      // }
      HAL_UART_Transmit(&hlpuart1, (uint8_t *)&message1, message1_len, 0xFFFF);

      HAL_TIM_IC_Start_DMA(&htim2, TIM_CHANNEL_2, (uint32_t *)rx_widths, RX_SYMBOLS);  /* re-arm */
    }

    // if (rx_done)
    // {
    //   DecodeWidths();
    //   HAL_UART_Transmit(&hlpuart1, (uint8_t *)message0, message0_len, 0xFFFF);
    //   for (uint32_t i = 0; i < rx_len; i++)
    //   {
    //     u8_to_hex(rx_buf[i], hex_out);
    //     HAL_UART_Transmit(&hlpuart1, hex_out, 2, 0xFFFF);   /* 2, not 3 */
    //   }
    //   HAL_UART_Transmit(&hlpuart1, (uint8_t *)message1, message1_len, 0xFFFF);

    //   HAL_TIM_IC_Start_DMA(&htim2, TIM_CHANNEL_2, (uint32_t *)rx_widths, RX_SYMBOLS);  /* re-arm */
    // }
    
    
    // HAL_UART_Transmit(&hlpuart1, (uint8_t *)&message0, message0_len, 0xFFFF);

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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_LPUART1;
  PeriphClkInit.Lpuart1ClockSelection = RCC_LPUART1CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 19200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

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
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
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
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger = TIM_TS_TI1FP1;
  sSlaveConfig.TriggerPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sSlaveConfig.TriggerFilter = 0;
  if (HAL_TIM_SlaveConfigSynchro(&htim2, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  

  /* USER CODE END TIM2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel2_3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);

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

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM2 || rx_done) return;
  uint32_t n = RX_SYMBOLS - __HAL_DMA_GET_COUNTER(&hdma_tim2_ch2);
  if (n > 0) {
    HAL_TIM_IC_Stop_DMA(htim, TIM_CHANNEL_2);
    rx_count = (uint16_t)n;
    rx_done  = 1;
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
