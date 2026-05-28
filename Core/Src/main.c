/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body - Signal triangulaire sans bruit
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef enum {
  DISPLAY_SINE_ONLY = 0,
  DISPLAY_TRIANGLE_ONLY = 1,
  DISPLAY_SQUARE_ONLY = 2,
  DISPLAY_ALL = 3
} DisplayMode;

typedef enum {
  WAVE_SINE = 0,
  WAVE_TRIANGLE = 1,
  WAVE_SQUARE = 2
} WaveformType;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SAMPLES              256
#define DAC_MAX              4095
#define DAC_MID              (DAC_MAX/2)
#define PI                   3.14159265f
#define UART_BAUDRATE        115200
#define SEND_INTERVAL_MS     50
#define LED_BLINK_MS         500
#define DEBOUNCE_DELAY_MS    50

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
DAC_HandleTypeDef hdac;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
// Tables de formes d'onde
uint16_t sineLUT[SAMPLES];
uint16_t triangleLUT[SAMPLES];
uint16_t squareLUT[SAMPLES];

// Variables de contrôle
volatile uint16_t dacIndex = 0;
volatile DisplayMode currentDisplay = DISPLAY_SINE_ONLY;
WaveformType activeWaveform = WAVE_SINE;

// Buffer UART
char uartBuffer[64];

// Gestion bouton
volatile uint8_t buttonPressed = 0;
volatile uint32_t lastButtonTime = 0;
uint32_t systemTime = 0;
uint32_t sampleCounter = 0;
uint8_t ledState = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_DAC_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */
void Generate_Waveforms(void);
void Update_DAC_Output(void);
void Send_Data_To_Dashboard(void);
void Send_System_Info(void);
void Int_To_Str(int32_t value, char* buffer, uint8_t decimals);
void Change_Display_Mode(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_DAC_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
  // Initialisation
  Generate_Waveforms();

  // Démarrage des périphériques
  if (HAL_DAC_Start(&hdac, DAC_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }

  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) {
    Error_Handler();
  }

  // Attente pour stabilisation
  HAL_Delay(100);

  // Message de démarrage
  char welcomeMsg[] =
    "\r\n"
    "========================================\r\n"
    "STM32 DAC Generator - Version corrigée\r\n"
    "========================================\r\n"
    "Press button to cycle display modes:\r\n"
    "  Mode 0: SINE only\r\n"
    "  Mode 1: TRIANGLE only (SANS BRUIT)\r\n"
    "  Mode 2: SQUARE only\r\n"
    "  Mode 3: ALL signals\r\n"
    "Format: S:xxx.xx,T:xxx.xx,Q:xxx.xx\r\n"
    "\r\n";

  HAL_UART_Transmit(&huart2, (uint8_t*)welcomeMsg, strlen(welcomeMsg), 100);

  // Message initial
  char initMsg[50];
  snprintf(initMsg, sizeof(initMsg), "Display Mode: SINE ONLY\r\n");
  HAL_UART_Transmit(&huart2, (uint8_t*)initMsg, strlen(initMsg), 100);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t lastSendTime = HAL_GetTick();
  uint32_t lastBlinkTime = lastSendTime;
  uint32_t lastStatusTime = lastSendTime;

  while (1)
  {
    systemTime = HAL_GetTick();

    // 1. Gestion du bouton (NON-BLOQUANT)
    if (buttonPressed)
    {
      buttonPressed = 0;
      Change_Display_Mode();
    }

    // 2. Envoi des données au dashboard
    if (systemTime - lastSendTime >= SEND_INTERVAL_MS)
    {
      lastSendTime = systemTime;
      Send_Data_To_Dashboard();
    }

    // 3. Clignotement LED
    if (systemTime - lastBlinkTime >= LED_BLINK_MS)
    {
      lastBlinkTime = systemTime;
      ledState = !ledState;
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, ledState ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }

    // 4. Infos système
    if (systemTime - lastStatusTime >= 10000)
    {
      lastStatusTime = systemTime;
      Send_System_Info();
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  * @brief DAC Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC_Init(void)
{

  /* USER CODE BEGIN DAC_Init 0 */

  /* USER CODE END DAC_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC_Init 1 */

  /* USER CODE END DAC_Init 1 */

  /** DAC Initialization
  */
  hdac.Instance = DAC;
  if (HAL_DAC_Init(&hdac) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC_Init 2 */

  /* USER CODE END DAC_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8399;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 39;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 - INTERRUPT MODE */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init */
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/**
  * @brief  Génère les tables LUT - TRIANGLE 100% SANS BRUIT
  */
void Generate_Waveforms(void)
{
  for (int i = 0; i < SAMPLES; i++)
  {
    // ============================================
    // SIGNAL SINUSOÏDAL
    // ============================================
    float angle = 2.0f * PI * (float)i / (float)SAMPLES;
    float sine = sinf(angle);
    sineLUT[i] = (uint16_t)((sine + 1.0f) * (DAC_MAX / 2.0f));

    // ============================================
    // SIGNAL TRIANGULAIRE - VERSION ULTRA PROPRE
    // Calculs entiers uniquement pour éliminer tout bruit
    // ============================================
    if (i <= SAMPLES / 2)
    {
      // Montée linéaire: 0 -> 4095
      // Utiliser uint32_t pour éviter overflow pendant calcul
      uint32_t temp = ((uint32_t)i * 2UL * (uint32_t)DAC_MAX) / (uint32_t)SAMPLES;
      triangleLUT[i] = (uint16_t)temp;
    }
    else
    {
      // Descente linéaire: 4095 -> 0
      uint32_t temp = ((uint32_t)(SAMPLES - i) * 2UL * (uint32_t)DAC_MAX) / (uint32_t)SAMPLES;
      triangleLUT[i] = (uint16_t)temp;
    }

    // ============================================
    // SIGNAL CARRÉ
    // ============================================
    squareLUT[i] = (i < SAMPLES / 2) ? 0 : DAC_MAX;
  }

  // Message de confirmation avec valeurs de test
  char debugMsg[150];
  snprintf(debugMsg, sizeof(debugMsg),
    "LUT Generated (Clean Triangle):\r\n"
    "  Triangle[0]=%u [64]=%u [128]=%u [192]=%u [255]=%u\r\n",
    triangleLUT[0], triangleLUT[64], triangleLUT[128],
    triangleLUT[192], triangleLUT[255]);
  HAL_UART_Transmit(&huart2, (uint8_t*)debugMsg, strlen(debugMsg), 100);
}

/**
  * @brief  Met à jour la sortie DAC selon le mode d'affichage
  */
void Update_DAC_Output(void)
{
  uint16_t dacValue = 0;

  switch (currentDisplay)
  {
    case DISPLAY_SINE_ONLY:
      dacValue = sineLUT[dacIndex];
      activeWaveform = WAVE_SINE;
      break;

    case DISPLAY_TRIANGLE_ONLY:
      dacValue = triangleLUT[dacIndex];
      activeWaveform = WAVE_TRIANGLE;
      break;

    case DISPLAY_SQUARE_ONLY:
      dacValue = squareLUT[dacIndex];
      activeWaveform = WAVE_SQUARE;
      break;

    case DISPLAY_ALL:
      dacValue = sineLUT[dacIndex];
      activeWaveform = WAVE_SINE;
      break;
  }

  HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dacValue);
}

/**
  * @brief  Envoie les données au dashboard selon le mode d'affichage
  */
void Send_Data_To_Dashboard(void)
{
  int32_t sineCenti, triCenti, squareCenti;

  switch (currentDisplay)
  {
    case DISPLAY_SINE_ONLY:
      sineCenti = ((int32_t)sineLUT[dacIndex] * 20000 / DAC_MAX) - 10000;
      triCenti = -10000;
      squareCenti = -10000;
      break;

    case DISPLAY_TRIANGLE_ONLY:
      sineCenti = -10000;
      triCenti = ((int32_t)triangleLUT[dacIndex] * 20000 / DAC_MAX) - 10000;
      squareCenti = -10000;
      break;

    case DISPLAY_SQUARE_ONLY:
      sineCenti = -10000;
      triCenti = -10000;
      squareCenti = ((int32_t)squareLUT[dacIndex] * 20000 / DAC_MAX) - 10000;
      break;

    case DISPLAY_ALL:
      sineCenti = ((int32_t)sineLUT[dacIndex] * 20000 / DAC_MAX) - 10000;
      triCenti = ((int32_t)triangleLUT[dacIndex] * 20000 / DAC_MAX) - 10000;
      squareCenti = ((int32_t)squareLUT[dacIndex] * 20000 / DAC_MAX) - 10000;
      break;
  }

  uint8_t pos = 0;

  // Sine
  uartBuffer[pos++] = 'S';
  uartBuffer[pos++] = ':';
  Int_To_Str(sineCenti, &uartBuffer[pos], 2);
  pos += strlen(&uartBuffer[pos]);

  // Triangle
  uartBuffer[pos++] = ',';
  uartBuffer[pos++] = 'T';
  uartBuffer[pos++] = ':';
  Int_To_Str(triCenti, &uartBuffer[pos], 2);
  pos += strlen(&uartBuffer[pos]);

  // Square
  uartBuffer[pos++] = ',';
  uartBuffer[pos++] = 'Q';
  uartBuffer[pos++] = ':';
  Int_To_Str(squareCenti, &uartBuffer[pos], 2);
  pos += strlen(&uartBuffer[pos]);

  uartBuffer[pos++] = '\r';
  uartBuffer[pos++] = '\n';
  uartBuffer[pos] = '\0';

  HAL_UART_Transmit(&huart2, (uint8_t*)uartBuffer, pos, 10);

  sampleCounter++;
}

/**
  * @brief  Envoie les informations système
  */
void Send_System_Info(void)
{
  char infoMsg[80];
  const char* displayNames[] = {"SINE ONLY", "TRIANGLE ONLY", "SQUARE ONLY", "ALL SIGNALS"};

  snprintf(infoMsg, sizeof(infoMsg),
    "STATS: Samples:%lu | Display:%s\r\n",
    sampleCounter,
    displayNames[currentDisplay]
  );

  HAL_UART_Transmit(&huart2, (uint8_t*)infoMsg, strlen(infoMsg), 100);
}

/**
  * @brief  Convertit entier en chaîne
  */
void Int_To_Str(int32_t value, char* buffer, uint8_t decimals)
{
  uint8_t pos = 0;

  if (value < 0)
  {
    buffer[pos++] = '-';
    value = -value;
  }

  int32_t divisor = 1;
  for (uint8_t i = 0; i < decimals; i++) divisor *= 10;

  int32_t integer = value / divisor;
  int32_t decimal = value % divisor;

  char temp[10];
  uint8_t tempPos = 0;

  do
  {
    temp[tempPos++] = '0' + (integer % 10);
    integer /= 10;
  } while (integer > 0);

  while (tempPos > 0)
  {
    buffer[pos++] = temp[--tempPos];
  }

  buffer[pos++] = '.';

  for (int8_t i = decimals - 1; i >= 0; i--)
  {
    int32_t digit = decimal;
    for (uint8_t j = 0; j < i; j++) digit /= 10;
    buffer[pos++] = '0' + (digit % 10);
  }

  buffer[pos] = '\0';
}

/**
  * @brief  Change le mode d'affichage (cycle 0->1->2->3->0...)
  */
void Change_Display_Mode(void)
{
  currentDisplay = (DisplayMode)((currentDisplay + 1) % 4);

  char msg[60];
  const char* names[] = {"SINE ONLY", "TRIANGLE ONLY", "SQUARE ONLY", "ALL SIGNALS"};
  snprintf(msg, sizeof(msg), "Display Mode: %s\r\n", names[currentDisplay]);
  HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 10);
}

/**
  * @brief  Callback d'interruption du Timer
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    Update_DAC_Output();
    dacIndex = (dacIndex + 1) % SAMPLES;
  }
}

/**
  * @brief  Callback d'interruption GPIO (BOUTON)
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_13)
  {
    uint32_t currentTime = HAL_GetTick();

    if ((currentTime - lastButtonTime) > DEBOUNCE_DELAY_MS)
    {
      lastButtonTime = currentTime;
      buttonPressed = 1;
    }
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
