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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "flash.h"
//#include "gps.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
typedef struct{

    // calculated values
    float dec_longitude;
    float dec_latitude;
    float altitude_ft;

    // GGA - Global Positioning System Fixed Data
    float nmea_longitude;
    float nmea_latitude;
    float utc_time;
    char ns, ew;
    int lock;
    int satelites;
    float hdop;
    float msl_altitude;
    char msl_units;

    // RMC - Recommended Minimmum Specific GNS Data
    char rmc_status;
    float speed_k;
    float course_d;
    int date;

    // GLL
    char gll_status;

    // VTG - Course over ground, ground speed
    float course_t; // ground speed true
    char course_t_unit;
    float course_m; // magnetic
    char course_m_unit;
    char speed_k_unit;
    float speed_km; // speek km/hr
    char speed_km_unit;
} GPS_t;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define GPSBUFSIZE  128 * 6 // GPS buffer size
#define MAXRUNLENMIN 10     //Rundenlänge in Minuten

#define EARTH_RADIUS 6371000.0
#define DEG_TO_RAD (M_PI / 180.0)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim15;
TIM_HandleTypeDef htim16;
TIM_HandleTypeDef htim17;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
uint8_t rx_data = 0;
char rx_buffer_UART[GPSBUFSIZE];
char rx_buffer_PARSE[GPSBUFSIZE];
uint16_t rx_index = 0;
bool dataIsUpdated = false;
bool B1 = false;

bool timingActive = false;
uint8_t durchlauf = 1;
uint32_t timerMS = 0;

//Auswertung
uint8_t avgSpeedPerSec1[MAXRUNLENMIN * 60];
uint8_t avgSpeedPerSec2[MAXRUNLENMIN * 60];
uint16_t avgSpeedPerSecCnt = 0;

GPS_t GPS;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM16_Init(void);
static void MX_TIM17_Init(void);
static void MX_TIM15_Init(void);
/* USER CODE BEGIN PFP */
void GPS_Init();
void GPS_UART_Read();
//int GPS_validate(char *nmeastr);
void GPS_parse();
float GPS_nmea_to_dec(float deg_coord, char nsew);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void GPS_get_field(const char *sentence, int field,
                          char *result, size_t result_size)
{
    if (result_size == 0)
        return;

    result[0] = '\0';

    if (sentence == NULL || field < 1)
        return;

    const char *p = sentence;

    for (int i = 0; i < field; i++)
    {
        p = strchr(p, ',');

        if (p == NULL)
            return;

        p++;
    }

    size_t i = 0;

    while (*p != ',' &&
           *p != '*' &&
           *p != '\r' &&
           *p != '\n' &&
           *p != '\0' &&
           i < result_size - 1)
    {
        result[i++] = *p++;
    }

    result[i] = '\0';
}

static float GPS_get_float(const char *sentence, int field)
{
    char value[20];

    GPS_get_field(sentence, field, value, sizeof(value));

    return strtof(value, NULL);
}

static int GPS_get_int(const char *sentence, int field)
{
    char value[20];

    GPS_get_field(sentence, field, value, sizeof(value));

    return atoi(value);
}

static char GPS_get_char(const char *sentence, int field)
{
    char value[20];

    GPS_get_field(sentence, field, value, sizeof(value));

    return value[0];
}

// ============================================================
// Convert NMEA coordinates to decimal degrees
// ============================================================

float GPS_nmea_to_dec(float deg_coord, char nsew)
{
    int degree = (int)(deg_coord / 100.0f);

    float minutes = deg_coord - degree * 100.0f;

    float decimal = degree + minutes / 60.0f;

    if (nsew == 'S' || nsew == 'W')
    {
        decimal *= -1.0f;
    }

    return decimal;
}

// ============================================================
// Validate NMEA checksum
// ============================================================

static int GPS_valid_checksum(const char *sentence)
{
    if (sentence == NULL || sentence[0] != '$')
        return 0;

    const char *star = strchr(sentence, '*');

    if (star == NULL || strlen(star) != 3)
        return 0;

    char *end;
    unsigned long expected = strtoul(star + 1, &end, 16);

    if (*end != '\0' || end != star + 3 || expected > 255)
        return 0;

    uint8_t checksum = 0;

    for (const char *p = sentence + 1; p < star; p++)
    {
        checksum ^= (uint8_t)*p;
    }

    return checksum == (uint8_t)expected;
}

// ============================================================
// Parse GPS buffer
// ============================================================

void GPS_parse(void)
{
    char sentence[128];
    int index = 0;
    int collecting = 0;

    for (int i = 0; i < GPSBUFSIZE; i++)
    {
        char c = rx_buffer_PARSE[i];

        // Start of a new NMEA sentence
        if (c == '$')
        {
            index = 0;
            sentence[index++] = c;
            collecting = 1;
        }

        // End of NMEA sentence
        else if (c == '\n')
        {
            if (!collecting)
                continue;

            // Remove carriage return
            if (index > 0 && sentence[index - 1] == '\r')
                index--;

            sentence[index] = '\0';

            index = 0;
            collecting = 0;

            // Ignore invalid sentences
            if (!GPS_valid_checksum(sentence))
                continue;

            // --------------------------------------------
            // GGA - Global Positioning System Fix Data
            // --------------------------------------------
            if (!strncmp(sentence, "$GPGGA", 6))
            {
                GPS.utc_time       = GPS_get_float(sentence, 1);
                GPS.nmea_latitude  = GPS_get_float(sentence, 2);
                GPS.ns             = GPS_get_char(sentence, 3);
                GPS.nmea_longitude = GPS_get_float(sentence, 4);
                GPS.ew             = GPS_get_char(sentence, 5);

                GPS.lock           = GPS_get_int(sentence, 6);
                GPS.satelites      = GPS_get_int(sentence, 7);
                GPS.hdop           = GPS_get_float(sentence, 8);

                GPS.msl_altitude   = GPS_get_float(sentence, 9);
                GPS.msl_units      = GPS_get_char(sentence, 10);

                if (GPS.lock > 0 &&
                    (GPS.ns == 'N' || GPS.ns == 'S') &&
                    (GPS.ew == 'E' || GPS.ew == 'W'))
                {
                    GPS.dec_latitude =
                        GPS_nmea_to_dec(GPS.nmea_latitude, GPS.ns);

                    GPS.dec_longitude =
                        GPS_nmea_to_dec(GPS.nmea_longitude, GPS.ew);

                    if (GPS.msl_units == 'M')
                    {
                        GPS.altitude_ft =
                            GPS.msl_altitude * 3.28084f;
                    }
                    else
                    {
                        GPS.altitude_ft = 0.0f;
                    }
                }
                else
                {
                    GPS.dec_latitude = 0.0f;
                    GPS.dec_longitude = 0.0f;
                    GPS.altitude_ft = 0.0f;
                }
            }

            // --------------------------------------------
            // RMC - Recommended Minimum GNSS Data
            // --------------------------------------------
            else if (!strncmp(sentence, "$GPRMC", 6))
            {
                GPS.utc_time   = GPS_get_float(sentence, 1);
                GPS.rmc_status = GPS_get_char(sentence, 2);

                GPS.speed_k    = GPS_get_float(sentence, 7);
                GPS.course_d   = GPS_get_float(sentence, 8);
                GPS.date       = GPS_get_int(sentence, 9);
            }

            // --------------------------------------------
            // GLL - Geographic Position
            // --------------------------------------------
            else if (!strncmp(sentence, "$GPGLL", 6))
            {
                GPS.gll_status = GPS_get_char(sentence, 6);
            }

            // --------------------------------------------
            // VTG - Course Over Ground and Speed
            // --------------------------------------------
            else if (!strncmp(sentence, "$GPVTG", 6))
            {
                GPS.course_t =
                    GPS_get_float(sentence, 1);

                GPS.course_t_unit =
                    GPS_get_char(sentence, 2);

                GPS.course_m =
                    GPS_get_float(sentence, 3);

                GPS.course_m_unit =
                    GPS_get_char(sentence, 4);

                GPS.speed_k =
                    GPS_get_float(sentence, 5);

                GPS.speed_k_unit =
                    GPS_get_char(sentence, 6);

                GPS.speed_km =
                    GPS_get_float(sentence, 7);

                GPS.speed_km_unit =
                    GPS_get_char(sentence, 8);
            }
        }

        // Collect characters
        else if (collecting)
        {
            if (index < (int)sizeof(sentence) - 1)
            {
                sentence[index++] = c;
            }
            else
            {
                // Sentence too long, discard it
                index = 0;
                collecting = 0;
            }
        }
    }
}

// ============================================================
// Calculate Distance between two GPS coordinates using Haversine formula
// ============================================================

double GPS_CalculateDistance(double lat1, double lon1,
                             double lat2, double lon2)
{
    // Convert degrees to radians
    lat1 *= DEG_TO_RAD;
    lon1 *= DEG_TO_RAD;
    lat2 *= DEG_TO_RAD;
    lon2 *= DEG_TO_RAD;

    // Calculate differences
    double dLat = lat2 - lat1;
    double dLon = lon2 - lon1;

    // Haversine formula
    double a = sin(dLat / 2.0) * sin(dLat / 2.0) +
               cos(lat1) * cos(lat2) *
               sin(dLon / 2.0) * sin(dLon / 2.0);

    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));

    return EARTH_RADIUS * c;
}

// ============================================================
// Timing App
// ============================================================

void Timingapp(void)
{
  if(timingActive == true)
  {
    
  }
  //Wien New York distanz mal als Test
  double lat1 = 40.712728;
  double lon1 = -74.006015;
  
  double lat2 = 48.2083;
  double lon2 = 16.3731;

  double distance = GPS_CalculateDistance(lat1, lon1, lat2, lon2);

  //Uhrzeit aus GPS ziehen -> Startpunkt
  //Aufzeichen welche Distanz wir gefahren sind 
  //Geschwindigkeit vielleicht zusätzlich hernehmen
  
  //Ende -> endgültige Zeit berechnen Uhrzeit Plus 1ms Timer
}

//#############################################################################

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (rx_index < GPSBUFSIZE)
  {
      rx_buffer_UART[rx_index++] = rx_data;
  }
	HAL_UART_Receive_IT(&huart2, &rx_data, 1);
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
    //GPS Verarbeitung
    memcpy(rx_buffer_PARSE, rx_buffer_UART, GPSBUFSIZE);

    //UART buffer reset
	  memset(rx_buffer_UART, 0, sizeof(rx_buffer_UART));
    rx_index = 0;

    //Update GPS struct and data
    GPS_parse();
  }
  //Knopf zum Start und Stoppen der Zeitmessung + Durchlaufwechsel
  if(GPIO_Pin == B1_Pin)
  {
    if(timingActive == false && durchlauf == 1)
    {
      timerMS = 0;
      HAL_TIM_Base_Start_IT(&htim17);
      timingActive = true;
    }
    else if(timingActive == true && durchlauf == 1)
    {
      HAL_TIM_Base_Stop_IT(&htim17);
      timingActive = false;
      durchlauf = 2;
      //HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    }
    else if(timingActive == false && durchlauf == 2)
    {
      timerMS = 0;
      HAL_TIM_Base_Start_IT(&htim17);
      timingActive = true;
    }
    else if(timingActive == true && durchlauf == 2)
    {
      HAL_TIM_Base_Stop_IT(&htim17);
      timingActive = false;
      durchlauf = 1;
      //HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
    }
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  //10 Hz
  if(htim == &htim15)
  {
    //LED State Anzeige
    if(timingActive == true)
    {
      HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }
    else if(timingActive == false)
    {
      if(durchlauf == 1)HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
      else if(durchlauf == 2)HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    }
  }
  //1 Hz
  if(htim == &htim16)
  {
    Timingapp();
  }
  //1 ms
  if(htim == &htim17)
  {
    timerMS++;
  }
}

/*
4. Usage in main.c

Settings_t cfg;

 

int main(void)

{

    HAL_Init();

    SystemClock_Config();

    /* ... peripheral init ... */

 

    if (!Settings_Load(&cfg)) {

        /* First boot or corrupt data: defaults are already loaded */

        Settings_Save(&cfg);

    }

 

    cfg.boot_count++;

    Settings_Save(&cfg);        /* persists across power cycles */

 

    while (1) { /* ... */ }

}
*/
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
  MX_TIM16_Init();
  MX_TIM17_Init();
  MX_TIM15_Init();

  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart2, &rx_data, 1);

  HAL_TIM_Base_Start_IT(&htim15);
  HAL_TIM_Base_Start_IT(&htim16);

  //Durchlauf 1 Anzeige
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
  //HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  huart2.Init.BaudRate = 9600;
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
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(PPS_GPIO_Port, &GPIO_InitStruct);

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
