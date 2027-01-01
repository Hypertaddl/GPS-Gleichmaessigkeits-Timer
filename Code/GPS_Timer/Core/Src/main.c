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
#include "flash.h"
#include "gps.h"
#include "tm1637.h"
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
TIM_HandleTypeDef htim15;
TIM_HandleTypeDef htim16;
TIM_HandleTypeDef htim17;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
extern GPS_t GPS;
extern uint8_t rx_data;
bool gpsDataReady = false;

float lat_prev = 0.0;
float lon_prev = 0.0; //Wien

//Auswertung der Zeitmessung
extern Auswertung_t DD;

float delta = -0.0f; //Wird am 7Seg Display angezeigt

//7Segment Display Config
tm1637_t seg=
{
  .gpio_clk = SEVENSEG_CLK_GPIO_Port,
  .pin_clk = SEVENSEG_CLK_Pin,
  .gpio_dat = SEVENSEG_DIO_GPIO_Port,
  .pin_dat = SEVENSEG_DIO_Pin,
  .seg_cnt = 4
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM16_Init(void);
static void MX_TIM17_Init(void);
static void MX_TIM15_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// ============================================================
// Timing Kladaradatsch
// ============================================================
float CalculateTimeDelta(void)
{
    static uint32_t index = 0;

    float distanceD2 = DD.distanzDurchlauf2;

    // Reset index when starting a new lap
    if(distanceD2 == 0)
        index = 0;

    // Advance until we find the matching distanceD2 interval
    while(index < DD.dd_index && DD.kursGPSundMS[index].kursMeter < distanceD2)
    {
      index++;
    }

    // Outside recorded range
    if(index == 0 || index > DD.dd_index)
        return 0.0f;

    float d1 = DD.kursGPSundMS[index - 1].kursMeter;
    float d2 = DD.kursGPSundMS[index].kursMeter;

    float t1 = DD.kursGPSundMS[index - 1].kursMillisek;
    float t2 = DD.kursGPSundMS[index].kursMillisek;

    // Linear interpolation
    float factor = (d2 > d1)
                 ? (distanceD2 - d1) / (d2 - d1)
                 : 0.0f;

    float interpolatedMS = t1 + factor * (t2 - t1);

    return ((float)DD.timerMSDurchlauf2 - interpolatedMS) / 1000.0f;
}

void Timingapp(void)
{
  if(DD.timingActive == false && DD.durchlauf == 1)
  {
    lat_prev = GPS.dec_latitude;
    lon_prev = GPS.dec_longitude;

    DD.dd_index = 0;
    DD.distanzDurchlauf1 = 0;
    DD.timerMSDurchlauf1 = 0;

    DD.kursGPSundMS[DD.dd_index].kursMeter = 0;
    DD.kursGPSundMS[DD.dd_index].kursMillisek = 0;
  }
  else if(DD.timingActive == true && DD.durchlauf == 1)
  {
    //Daten von erstem Lauf aufzeichnen
    DD.dd_index++;

    DD.kursGPSundMS[DD.dd_index].kursMillisek = DD.timerMSDurchlauf1;
    
    DD.kursGPSundMS[DD.dd_index].kursMeter = 
    DD.kursGPSundMS[DD.dd_index - 1].kursMeter +
    GPS_CalculateDistance(
        lat_prev,
        lon_prev,
        GPS.dec_latitude,
        GPS.dec_longitude
    );

    
  }
  else if(DD.timingActive == false && DD.durchlauf == 2)
  {
    lat_prev = GPS.dec_latitude;
    lon_prev = GPS.dec_longitude;

    //DD.dd_index = 0; Nicht auf 0 setzen
    DD.distanzDurchlauf2 = 0;
    DD.timerMSDurchlauf2 = 0;
  }
  else if(DD.timingActive == true && DD.durchlauf == 2)
  {
    //Daten zu erstem Lauf vergleichen und Delta berechnen
    DD.distanzDurchlauf2 += 
    GPS_CalculateDistance(
        lat_prev,
        lon_prev,
        GPS.dec_latitude,
        GPS.dec_longitude
    );

    delta = CalculateTimeDelta();

    //Nur wenn die Distanzdifferenz kleiner als 250m ist, wird das Delta direkt aus den ms berechnet und heruntergezählt
    if( (DD.distanzDurchlauf1 - DD.distanzDurchlauf2) < 250.0f )
    {
      delta = DD.timerMSDurchlauf1 - DD.timerMSDurchlauf2;
    } 
  }

  //Failsafe einfach nur dem MS Timer ausgeben.

  //delta = -12; //Testwert
  if(delta > 9.99f) delta = 9.99f;
  if(delta < -9.99f) delta = -9.99f;

  tm1637_disp_printf(&seg, "% .2f", delta); // oder tm1637_disp_printf(&seg, "%+.2f", value); für + Pluszeichen    Parkplatz falls es gelöscht wird: case '+':buff[i] = 0x46;break;
}

//#############################################################################

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  ReadGPSData();
  //Test HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  HAL_UART_Receive_IT(&huart2, &rx_data, 1);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  //GPS update PPS signal
  if(GPIO_Pin == PPS_Pin)
	{
    //Copy GPS data from UART buffer to parse buffer
    CopyGPSData();
    //Update GPS struct and data
    GPS_parse();
    gpsDataReady = true;
    //Test HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
  }
  
  //Knopf zum Start und Stoppen der Zeitmessung + Durchlaufwechsel
  if(GPIO_Pin == B1_Pin)
  {
    if(DD.timingActive == false && DD.durchlauf == 1)
    {
      HAL_TIM_Base_Start_IT(&htim17);
      DD.timingActive = true;
      //DD.durchlauf = 1;
    }
    else if(DD.timingActive == true && DD.durchlauf == 1)
    {
      HAL_TIM_Base_Stop_IT(&htim17);
      DD.timingActive = false;
      DD.durchlauf = 2;
    }
    else if(DD.timingActive == false && DD.durchlauf == 2)
    {
      HAL_TIM_Base_Start_IT(&htim17);
      DD.timingActive = true;
      //DD.durchlauf = 2;
    }
    else if(DD.timingActive == true && DD.durchlauf == 2)
    {
      HAL_TIM_Base_Stop_IT(&htim17);
      DD.timingActive = false;
      DD.durchlauf = 1;
    }
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  //10 Hz
  if(htim == &htim15)
  {
    //LED State Anzeige
    if(DD.timingActive == true)
    {
      //HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }
    else if(DD.timingActive == false)
    {
      if(DD.durchlauf == 1)HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
      else if(DD.durchlauf == 2)HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    }
  }
  //1 Hz
  if(htim == &htim16)
  {
    
  }
  //1 ms
  if(htim == &htim17)
  {
    if(DD.durchlauf == 1)DD.timerMSDurchlauf1++;
    if(DD.durchlauf == 2)DD.timerMSDurchlauf2++;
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

  if (!Settings_Load(&DD)) 
  {
      /* First boot or corrupt data: defaults are already loaded */
      Settings_Save(&DD);
  }

  //Settings_Save(&durchlaufDaten);        /* persists across power cycles */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_TIM16_Init();
  MX_TIM17_Init();
  MX_TIM15_Init();
  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart2, &rx_data, 1);
  HAL_TIM_Base_Start_IT(&htim15);
  HAL_TIM_Base_Start_IT(&htim16);

  //TM1637 Init
  tm1637_init(&seg);
  tm1637_brightness(&seg, 8);

  //Durchlauf 1 Anzeige
  //if(DD.durchlauf == 1)HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
  //HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if(gpsDataReady)
    {
      Timingapp();
      gpsDataReady = false;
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
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSE;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV8;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_TIM15
                              |RCC_PERIPHCLK_TIM16|RCC_PERIPHCLK_TIM17;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.Tim15ClockSelection = RCC_TIM15CLK_HCLK;
  PeriphClkInit.Tim16ClockSelection = RCC_TIM16CLK_HCLK;
  PeriphClkInit.Tim17ClockSelection = RCC_TIM17CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM15 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM15_Init(void)
{

  /* USER CODE BEGIN TIM15_Init 0 */

  /* USER CODE END TIM15_Init 0 */

  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM15_Init 1 */

  /* USER CODE END TIM15_Init 1 */
  htim15.Instance = TIM15;
  htim15.Init.Prescaler = 100 - 1;
  htim15.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim15.Init.Period = 1000 - 1;
  htim15.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim15.Init.RepetitionCounter = 0;
  htim15.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim15) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_DISABLE;
  sSlaveConfig.InputTrigger = TIM_TS_ITR0;
  if (HAL_TIM_SlaveConfigSynchro(&htim15, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim15, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM15_Init 2 */
  //HAL_NVIC_SetPriority(TIM1_BRK_TIM15_IRQn, 5, 0);
  /* USER CODE END TIM15_Init 2 */

}

/**
  * @brief TIM16 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM16_Init(void)
{

  /* USER CODE BEGIN TIM16_Init 0 */

  /* USER CODE END TIM16_Init 0 */

  /* USER CODE BEGIN TIM16_Init 1 */

  /* USER CODE END TIM16_Init 1 */
  htim16.Instance = TIM16;
  htim16.Init.Prescaler = 1000 - 1;
  htim16.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim16.Init.Period = 1000 - 1;
  htim16.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim16.Init.RepetitionCounter = 0;
  htim16.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim16) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM16_Init 2 */
  //HAL_NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 3, 0);
  /* USER CODE END TIM16_Init 2 */

}

/**
  * @brief TIM17 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM17_Init(void)
{

  /* USER CODE BEGIN TIM17_Init 0 */

  /* USER CODE END TIM17_Init 0 */

  /* USER CODE BEGIN TIM17_Init 1 */

  /* USER CODE END TIM17_Init 1 */
  htim17.Instance = TIM17;
  htim17.Init.Prescaler = 1 - 1;
  htim17.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim17.Init.Period = 1000 - 1;
  htim17.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim17.Init.RepetitionCounter = 0;
  htim17.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim17) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM17_Init 2 */
  //HAL_NVIC_SetPriority(TIM1_TRG_COM_TIM17_IRQn,1, 0);
  /* USER CODE END TIM17_Init 2 */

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
  huart2.Init.BaudRate = 57600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */
  HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, SEVENSEG_CLK_Pin|SEVENSEG_DIO_Pin, GPIO_PIN_SET);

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

  /*Configure GPIO pin : PPS_Pin */
  GPIO_InitStruct.Pin = PPS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(PPS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SEVENSEG_CLK_Pin SEVENSEG_DIO_Pin */
  GPIO_InitStruct.Pin = SEVENSEG_CLK_Pin|SEVENSEG_DIO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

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
