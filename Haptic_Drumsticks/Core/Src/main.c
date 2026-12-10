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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "cmsis_os2.h"
#include "drum_samples.h"
#include "stm32l4r5xx.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct { char id; int16_t ax, ay, az, gx, gy, gz; } imu_msg_t; // must match ESP sender (14 bytes)

typedef struct { const int16_t *data; uint32_t len; char* drum_id;} drum_t; // len in samples
drum_t drum_kick, drum_snare, drum_closed_hat, drum_mid_tom, drum_crash;

// Drum IDs: index into drums[]
typedef enum {
  DRUM_KICK = 0,
  DRUM_SNARE,
  DRUM_CLOSED_HAT,
  DRUM_MID_TOM,
  DRUM_CRASH,
  DRUM_COUNT
} drum_id_t;

typedef struct { float qw, qx, qy, qz; } q_t;

typedef struct { float x, y, z; } vec3_t;

// Running sums for averaging g_local at startup
typedef struct { vec3_t sum; vec3_t gyro_sum; uint32_t count; } g_cal_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

DAC_HandleTypeDef hdac1;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef hlpuart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;

SAI_HandleTypeDef hsai_BlockA1;
DMA_HandleTypeDef hdma_sai1_a;

TIM_HandleTypeDef htim6;

/* Definitions for ESPRead */
osThreadId_t ESPReadHandle;
const osThreadAttr_t ESPRead_attributes = {
  .name = "ESPRead",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for compute_trans */
osThreadId_t compute_transHandle;
const osThreadAttr_t compute_trans_attributes = {
  .name = "compute_trans",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* USER CODE BEGIN PV */
static uint8_t rx_dma[128];
static uint16_t rx_last;
static osMessageQueueId_t imuQueue;
static volatile uint32_t rx_bytes, rx_good, rx_bad;   // debug counters

// Sound: drum ID -> sample, and the sample currently playing
static drum_t *const drums[DRUM_COUNT] = {
  [DRUM_KICK]       = &drum_kick,
  [DRUM_SNARE]      = &drum_snare,
  [DRUM_CLOSED_HAT] = &drum_closed_hat,
  [DRUM_MID_TOM]    = &drum_mid_tom,
  [DRUM_CRASH]      = &drum_crash,
};
static const int16_t *volatile play_ptr;   // next sample to send
static volatile uint32_t play_left;        // samples still to send
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_DAC1_Init(void);
static void MX_TIM6_Init(void);
static void MX_SAI1_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
void ESP_reciever(void *argument);
void comp_trans(void *argument);

/* USER CODE BEGIN PFP */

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

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_DAC1_Init();
  MX_TIM6_Init();
  MX_SAI1_Init();
  MX_LPUART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  imuQueue = osMessageQueueNew(8, sizeof(imu_msg_t), NULL);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ESPRead */
  ESPReadHandle = osThreadNew(ESP_reciever, NULL, &ESPRead_attributes);

  /* creation of compute_trans */
  compute_transHandle = osThreadNew(comp_trans, NULL, &compute_trans_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 60;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_SAI1|RCC_PERIPHCLK_ADC;
  PeriphClkInit.Sai1ClockSelection = RCC_SAI1CLKSOURCE_PLLSAI1;
  PeriphClkInit.AdcClockSelection = RCC_ADCCLKSOURCE_PLLSAI1;
  PeriphClkInit.PLLSAI1.PLLSAI1Source = RCC_PLLSOURCE_MSI;
  PeriphClkInit.PLLSAI1.PLLSAI1M = 1;
  PeriphClkInit.PLLSAI1.PLLSAI1N = 41;
  PeriphClkInit.PLLSAI1.PLLSAI1P = RCC_PLLP_DIV4;
  PeriphClkInit.PLLSAI1.PLLSAI1Q = RCC_PLLQ_DIV2;
  PeriphClkInit.PLLSAI1.PLLSAI1R = RCC_PLLR_DIV8;
  PeriphClkInit.PLLSAI1.PLLSAI1ClockOut = RCC_PLLSAI1_SAI1CLK|RCC_PLLSAI1_ADC1CLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_ABOVE_80MHZ;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_ENABLE;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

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
  hi2c1.Init.Timing = 0x30A175AB;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  hlpuart1.FifoMode = UART_FIFOMODE_DISABLE;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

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
  huart2.Init.BaudRate = 460800;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief SAI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SAI1_Init(void)
{

  /* USER CODE BEGIN SAI1_Init 0 */

  /* USER CODE END SAI1_Init 0 */

  /* USER CODE BEGIN SAI1_Init 1 */

  /* USER CODE END SAI1_Init 1 */
  hsai_BlockA1.Instance = SAI1_Block_A;
  hsai_BlockA1.Init.AudioMode = SAI_MODEMASTER_TX;
  hsai_BlockA1.Init.Synchro = SAI_ASYNCHRONOUS;
  hsai_BlockA1.Init.OutputDrive = SAI_OUTPUTDRIVE_DISABLE;
  hsai_BlockA1.Init.NoDivider = SAI_MASTERDIVIDER_ENABLE;
  hsai_BlockA1.Init.FIFOThreshold = SAI_FIFOTHRESHOLD_EMPTY;
  hsai_BlockA1.Init.AudioFrequency = SAI_AUDIO_FREQUENCY_16K;
  hsai_BlockA1.Init.SynchroExt = SAI_SYNCEXT_DISABLE;
  hsai_BlockA1.Init.MonoStereoMode = SAI_MONOMODE;
  hsai_BlockA1.Init.CompandingMode = SAI_NOCOMPANDING;
  hsai_BlockA1.Init.TriState = SAI_OUTPUT_NOTRELEASED;
  if (HAL_SAI_InitProtocol(&hsai_BlockA1, SAI_I2S_STANDARD, SAI_PROTOCOL_DATASIZE_16BIT, 2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SAI1_Init 2 */

  /* USER CODE END SAI1_Init 2 */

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
  htim6.Init.Prescaler = 0;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 65535;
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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  HAL_PWREx_EnableVddIO2();

  /*Configure GPIO pins : PF0 PF1 PF2 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C2;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PA5 PA6 PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB2 PB6 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PE7 PE8 PE9 PE10
                           PE11 PE12 PE13 */
  GPIO_InitStruct.Pin = GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10
                          |GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PE14 PE15 */
  GPIO_InitStruct.Pin = GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF3_TIM1_COMP1;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : PB10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB12 PB13 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF13_SAI2;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB14 */
  GPIO_InitStruct.Pin = GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF14_TIM15;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PD8 PD9 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : PD14 PD15 */
  GPIO_InitStruct.Pin = GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM4;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : PC6 */
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF13_SAI2;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PC7 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PC8 PC9 PC10 PC11
                           PC12 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11
                          |GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF12_SDMMC1;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA9 */
  GPIO_InitStruct.Pin = GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PD0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : PD2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF12_SDMMC1;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : PB3 PB4 PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PE0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM4;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* ==========================================================================
 * UART RECEPTION: IMU frames from the ESP32 -> imuQueue
 * ========================================================================== */
static void parse_byte(uint8_t byte) {
  static uint8_t state, n, sum, buf[sizeof(imu_msg_t)];
  switch(state) {
    case 0: if (byte == 0xAA) state = 1; break;
    case 1: if (byte == 0xFF) {state = 2; n = 0; sum = 0;}
            else if (byte != 0xAA) state = 0;
            break;
    case 2: buf[n++] = byte; sum += byte;
            if (n == sizeof(buf)) state = 3;
            break;
    case 3: if (byte == sum) {
      osMessageQueuePut(imuQueue, buf, 0, 0);
      rx_good++;
    } else {
      rx_bad++;
    }
    state = 0;
    break;
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  if(huart->Instance != USART2) return;
  while(rx_last != Size % sizeof(rx_dma)) {
    parse_byte(rx_dma[rx_last]);
    rx_bytes++;
    rx_last = (rx_last + 1) % sizeof(rx_dma);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if(huart->Instance != USART2) return;
  rx_last = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma, sizeof(rx_dma));
}

/* ==========================================================================
 * MOTION PROCESSING: orientation, world-frame acceleration, velocity, position
 * ========================================================================== */

// Hamilton product a ⊗ b: the rotation b applied first, then a.
static q_t hamilton_product(q_t a, q_t b) {
  q_t r;
  r.qw = a.qw * b.qw - a.qx * b.qx - a.qy * b.qy - a.qz * b.qz;
  r.qx = a.qw * b.qx + a.qx * b.qw + a.qy * b.qz - a.qz * b.qy;
  r.qy = a.qw * b.qy - a.qx * b.qz + a.qy * b.qw + a.qz * b.qx;
  r.qz = a.qw * b.qz + a.qx * b.qy - a.qy * b.qx + a.qz * b.qw;
  return r;
}

// Update the quartenion based on the angular velocity
static void update_quarternion(q_t *q, float gx, float gy, float gz) {
  const float dt = 1.0f / 500.0f; // 500 Hz sample rate (1.0f, not 1: 1/500 in ints is 0)

  float dqx = 0.5f * gx * dt;
  float dqy = 0.5f * gy * dt;
  float dqz = 0.5f * gz * dt;

  float v2 = dqx * dqx + dqy * dqy + dqz * dqz;
  float alpha = (v2 < 1.0f) ? sqrtf(1.0f - v2) : 0.0f;

  q_t dq = {.qw = alpha, .qx = dqx, .qy = dqy, .qz = dqz};

  q_t r = hamilton_product(*q, dq);

  float n = sqrtf(r.qw * r.qw + r.qx * r.qx + r.qy * r.qy + r.qz * r.qz);
  if (n > 0.0f) {
    r.qw /= n; r.qx /= n; r.qy /= n; r.qz /= n;
  }

  *q = r;
}

// Mahony filter gains
#define MAHONY_KP 1.0f
#define MAHONY_KI 0.02f

// Zero-velocity update (ZUPT) thresholds: when the stick is still, force velocity to 0
#define ZUPT_GYRO_THRESH   0.1f
#define ZUPT_ACCEL_THRESH  0.5f 
#define ZUPT_SAMPLES       50 

// Mahony only corrects when the stick is nearly still
#define MAHONY_ACCEL_GATE  0.05f 
#define MAHONY_GYRO_GATE   0.5f 

#define BETA 0.01f // learning curve

// Mahony complementary filter: corrects the gyro's roll/pitch drift using the
// accelerometer's measurement of gravity, then integrates with update_quarternion.
static void mahony_update(q_t *q, vec3_t *e_int,
                          float gx, float gy, float gz,
                          float ax, float ay, float az, float g) {
  const float dt = 1.0f / 500.0f; // 500 Hz sample rate

  float a_norm = sqrtf(ax * ax + ay * ay + az * az);
  float w_norm = sqrtf(gx * gx + gy * gy + gz * gz);

  // Only trust the accelerometer when the stick is nearly still: |a| within a few
  // percent of g AND barely rotating.
  if (fabsf(a_norm - g) < MAHONY_ACCEL_GATE * g && w_norm < MAHONY_GYRO_GATE) {
    // Measured "up" direction in the body frame (unit vector)
    ax /= a_norm; ay /= a_norm; az /= a_norm;

    // Estimated "up" direction in the body frame from the current q:
    // world (0,0,1) rotated into the body frame (third row of the rotation matrix)
    float vx = 2.0f * (q->qx * q->qz - q->qw * q->qy);
    float vy = 2.0f * (q->qw * q->qx + q->qy * q->qz);
    float vz = 1.0f - 2.0f * (q->qx * q->qx + q->qy * q->qy);

    // Error = measured × estimated: the axis (and amount) to rotate to line them up
    float ex = ay * vz - az * vy;
    float ey = az * vx - ax * vz;
    float ez = ax * vy - ay * vx;

    // Integral term: accumulates a constant gyro bias and cancels it
    if (MAHONY_KI > 0.0f) {
      e_int->x += MAHONY_KI * ex * dt;
      e_int->y += MAHONY_KI * ey * dt;
      e_int->z += MAHONY_KI * ez * dt;
    }

    // Proportional term: nudge the rotation rate toward the gravity direction
    gx += MAHONY_KP * ex;
    gy += MAHONY_KP * ey;
    gz += MAHONY_KP * ez;
  }

  // The bias estimate is applied even when the accelerometer is skipped
  gx += e_int->x;
  gy += e_int->y;
  gz += e_int->z;

  // Integrate the corrected rates (also re-normalizes q)
  update_quarternion(q, gx, gy, gz);
}

// Rotate a body-frame acceleration (the stick's own axes) into the world frame
// g: local gravity magnitude (m/s²) to subtract from world z, from calibration
static vec3_t normalise_acceleration(const q_t *q, float ax, float ay, float az, float g) {
  // Squares
  float qx_qx = q->qx * q->qx;
  float qy_qy = q->qy * q->qy;
  float qz_qz = q->qz * q->qz;

  // Cross products
  float qx_qy = q->qx * q->qy;
  float qx_qz = q->qx * q->qz;
  float qy_qz = q->qy * q->qz;
  float qw_qx = q->qw * q->qx;
  float qw_qy = q->qw * q->qy;
  float qw_qz = q->qw * q->qz;

  vec3_t aw;
  aw.x = (1.0f - 2.0f * (qy_qy + qz_qz)) * ax
       + 2.0f * (qx_qy - qw_qz) * ay
       + 2.0f * (qx_qz + qw_qy) * az;

  aw.y = 2.0f * (qx_qy + qw_qz) * ax
       + (1.0f - 2.0f * (qx_qx + qz_qz)) * ay
       + 2.0f * (qy_qz - qw_qx) * az;

  aw.z = (2.0f * (qx_qz - qw_qy) * ax
       + 2.0f * (qy_qz + qw_qx) * ay
       + (1.0f - 2.0f * (qx_qx + qy_qy)) * az) - g;

  return aw;
}

// Slowly track the gyro bias as it drifts with temperature.
static void temperature_correction(vec3_t *gyro_bias_out, float raw_gx, float raw_gy, float raw_gz) {
  gyro_bias_out->x = (1.0f - BETA) * gyro_bias_out->x + BETA * raw_gx;
  gyro_bias_out->y = (1.0f - BETA) * gyro_bias_out->y + BETA * raw_gy;
  gyro_bias_out->z = (1.0f - BETA) * gyro_bias_out->z + BETA * raw_gz;
}

// Trapezoidal integration of acceleration into velocity over one sample:
static void integrate_acceleration(const vec3_t *a_lin, const vec3_t *a_prev, vec3_t *vel) {
  const float dt = 1.0f / 500.0f; // 500 Hz sample rate

  vel->x += 0.5f * (a_prev->x + a_lin->x) * dt;
  vel->y += 0.5f * (a_prev->y + a_lin->y) * dt;
  vel->z += 0.5f * (a_prev->z + a_lin->z) * dt;
}

// Trapezoidal integration of velocity into position over one sample:
static void integrate_velocity(const vec3_t *v, const vec3_t *v_prev, vec3_t *pos) {
  const float dt = 1.0f / 500.0f; // 500 Hz sample rate

  pos->x += 0.5f * (v_prev->x + v->x) * dt;
  pos->y += 0.5f * (v_prev->y + v->y) * dt;
  pos->z += 0.5f * (v_prev->z + v->z) * dt;
}

// g_mag: |gyro| (rad/s, bias removed); a_mag: |accel| (m/s²); g: local gravity (m/s²)
// still_count: consecutive still samples so far, updated in place (keep it across calls)
// Returns 1 once the stick has been still for ZUPT_SAMPLES samples in a row (100 ms).
static int zupt_detect(float g_mag, float a_mag, float g, uint32_t *still_count) {
  // Still = barely rotating AND accel reads ~1 g (gravity only, no motion)
  if (g_mag < ZUPT_GYRO_THRESH && fabsf(a_mag - g) < ZUPT_ACCEL_THRESH) {
    if (*still_count < ZUPT_SAMPLES) (*still_count)++;
  } else {
    *still_count = 0;
  }
  return *still_count >= ZUPT_SAMPLES;
}

// Startup calibration over G_CAL_SAMPLES samples (0.5 s at 500 Hz) while the stick
// is still.
#define G_CAL_SAMPLES 250
static int calibrate_g_local(g_cal_t *c, float ax, float ay, float az,
                             float gx, float gy, float gz,
                             float *g_out, vec3_t *gyro_bias_out) {
  c->sum.x += ax;
  c->sum.y += ay;
  c->sum.z += az;

  c->gyro_sum.x += gx;
  c->gyro_sum.y += gy;
  c->gyro_sum.z += gz;

  if (++c->count < G_CAL_SAMPLES) return 0;

  // Gravity: length of the average accel vector
  float mx = c->sum.x / c->count;
  float my = c->sum.y / c->count;
  float mz = c->sum.z / c->count;
  *g_out = sqrtf(mx * mx + my * my + mz * mz);

  // Gyro bias: average reading on each axis
  gyro_bias_out->x = c->gyro_sum.x / c->count;
  gyro_bias_out->y = c->gyro_sum.y / c->count;
  gyro_bias_out->z = c->gyro_sum.z / c->count;
  return 1;
}

/* ==========================================================================
 * SOUND PROCESSING: drum samples -> SAI1 (I2S) via DMA
 * ========================================================================== */
#define KICK_BASE_F 77.0f
#define MID_TOM_BASE_F 97.0f
#define AUDIO_FS        16000.0f  
#define KICK_BASE_F_MAX 25.8f
#define MID_TOM_BASE_F_MAX 36.3f
#define KICK_PITCH_TAU  0.035f    
#define TOM_PITCH_TAU   0.060f               

typedef struct {
  const int16_t *data;
  uint32_t len;
  float pos;
  float depth;
  float Ep, decay;
  float gain;
  uint8_t active;
} kt_sound_t;

static volatile kt_sound_t kt_sound;

/*
Kick will always play full volume as it will come from a button on the sticks
*/

static void KICK_AND_TOMS(const drum_t *drum, float impact_speed, float strike_angle) {
  float f_base, df_max, tau;

  if (drum == &drum_kick) {
    f_base = KICK_BASE_F;    df_max = KICK_BASE_F_MAX;    tau = KICK_PITCH_TAU;
  } else {
    f_base = MID_TOM_BASE_F; df_max = MID_TOM_BASE_F_MAX; tau = TOM_PITCH_TAU;
  }
  // Pitch Depth
  float depth   = (df_max / f_base) * impact_speed * impact_speed * strike_angle;
  // Exponential Decay per sample
  float e_decay = expf(-1.0f / (tau * AUDIO_FS));   // once per hit, not per sample

  // The audio DMA callback reads this voice, so update it atomically.
  __disable_irq();
  kt_sound.data = drum->data;
  kt_sound.len = drum->len;
  kt_sound.pos = 0.0f;
  kt_sound.depth = depth;
  kt_sound.Ep = 1.0f;
  kt_sound.decay = e_decay;
  kt_sound.gain = impact_speed;
  kt_sound.active = (drum->len > 1);
  __enable_irq();
}

static void KICK_AND_TOMS_fill(int16_t *audio_buf, uint32_t n) {
  volatile kt_sound_t *vc = &kt_sound;

  for (uint32_t i = 0; i < n; i++) {
    uint32_t position = (uint32_t)vc->pos;   // whole sample index
    // Checks if there is sounds left to play
    if (!vc->active || position + 1 >= vc->len) {
      vc->active = 0;
      audio_buf[i] = 0;
      continue;
    }

    float frac = vc->pos - (float)position;
    float s0 = (float)vc->data[position];
    float s1 = (float)vc->data[position + 1];
    audio_buf[i] = (int16_t)(vc->gain * (s0 + frac * (s1 - s0)));

    float rate = 1.0f + vc->depth * vc->Ep;
    vc->pos += rate;
    // Keeps track of the exponential decay
    vc->Ep *= vc->decay;
  }
}


#define SNARE_PITCH_TAU   0.030f  
#define SNARE_WIRE_TAU    0.120f 
#define SNARE_BASE_F 192.0f
#define SNARE_BASE_F_MAX 25.2f
#define SNARE_WIRE_LEVEL  12000.0f   // wire noise level at full speed and full jerk

typedef struct {
  const int16_t *data;
  uint32_t len;
  float pos;
  float depth;       
  float Ep, decay;            
  float Ep_wire, wire_decay;   
  float wire_gain;             
  float gain;       
  uint8_t active;
} s_sound_t;

static volatile s_sound_t s_sound;

static void SNARE(const drum_t *drum, float impact_speed, float strike_angle, float jerk) {

  // Pitch Depth
  float depth   = (SNARE_BASE_F_MAX / SNARE_BASE_F) * impact_speed * impact_speed * strike_angle;
  // Exponential Decay per sample
  float decay = expf(-1.0f / (SNARE_PITCH_TAU * AUDIO_FS));   // once per hit, not per sample
  float wire_decay = expf(-1.0f / (SNARE_WIRE_TAU * AUDIO_FS));
  // Sharper hits (high jerk) rattle the wires more: 40% at jerk = 0, 100% at jerk = 1
  float wire_gain = SNARE_WIRE_LEVEL * impact_speed * (0.4f + 0.6f * jerk);

  // The audio DMA callback reads this voice, so update it atomically.
  __disable_irq();
  s_sound.data = drum->data;
  s_sound.len = drum->len;
  s_sound.pos = 0.0f;
  s_sound.depth = depth;
  s_sound.Ep = 1.0f;
  s_sound.decay = decay;
  s_sound.Ep_wire = 1.0f;
  s_sound.wire_decay = wire_decay;
  s_sound.wire_gain = wire_gain;
  s_sound.gain = impact_speed;
  s_sound.active = (drum->len > 1);
  __enable_irq();
}

static void SNARE_fill(int16_t *audio_buf, uint32_t n) {
  volatile s_sound_t *vc = &s_sound;

  for (uint32_t i = 0; i < n; i++) {
    uint32_t position = (uint32_t)vc->pos;   // whole sample index
    // Checks if there is sounds left to play
    if (!vc->active || position + 1 >= vc->len) {
      vc->active = 0;
      audio_buf[i] = 0;
      continue;
    }

    // Linear interpolation between neighbouring samples
    float frac = vc->pos - (float)position;
    float s0 = (float)vc->data[position];
    float s1 = (float)vc->data[position + 1];
    float shell = vc->gain * (s0 + frac * (s1 - s0));

    // Wires: a new random value every sample, faded by the wire envelope
    float noise = 2.0f * (float)rand() / (float)RAND_MAX - 1.0f;   // random value in [-1, 1]
    float wires = vc->wire_gain * vc->Ep_wire * noise;

    // Mix and clip to the int16 range so loud hits don't wrap around
    float y = shell + wires;
    if (y >  32767.0f) y =  32767.0f;
    if (y < -32768.0f) y = -32768.0f;
    audio_buf[i] = (int16_t)y;

    float rate = 1.0f + vc->depth * vc->Ep;
    vc->pos += rate;
    // Keeps track of the exponential decay
    vc->Ep *= vc->decay;
    vc->Ep_wire *= vc->wire_decay;
  }
}


#define HAT_HIGH_TAU       0.008f  
#define HAT_LOW_TAU        0.045f    
#define HAT_HIGH_LEVEL     8000.0f
#define HAT_LOW_LEVEL      6000.0f

#define CRASH_HIGH_TAU     0.020f   
#define CRASH_LOW_TAU_LO   0.8f     
#define CRASH_LOW_TAU_HI   1.6f   
#define CRASH_HIGH_LEVEL   8000.0f
#define CRASH_LOW_LEVEL    6000.0f

#define CYM_OFF_LEVEL      1e-4f    

typedef struct {
  const int16_t *data;
  uint32_t len;
  uint32_t pos;                 
  float gain;                  
  float Ep_high, high_decay;
  float Ep_low, low_decay;      
  float high_gain;            
  float low_gain;
  uint8_t active;
} c_sound_t;

static volatile c_sound_t c_sound;

static void CYMBAL(const drum_t *drum, float impact_speed, float strike_angle, float jerk) {
  float high_tau, low_tau, high_level, low_level;

  if (drum == &drum_crash) {
    high_tau = CRASH_HIGH_TAU;
    low_tau  = CRASH_LOW_TAU_LO + (CRASH_LOW_TAU_HI - CRASH_LOW_TAU_LO) * impact_speed;
    high_level = CRASH_HIGH_LEVEL;  low_level = CRASH_LOW_LEVEL;
  } else {
    high_tau = HAT_HIGH_TAU;
    low_tau  = HAT_LOW_TAU;
    high_level = HAT_HIGH_LEVEL;    low_level = HAT_LOW_LEVEL;
  }

  // Glancing hits (low strike_angle) ring up to 1.5x longer than straight-down hits
  low_tau *= (1.5f - 0.5f * strike_angle);

  // Exponential Decay per sample
  float high_decay = expf(-1.0f / (high_tau * AUDIO_FS));   // once per hit, not per sample
  float low_decay  = expf(-1.0f / (low_tau  * AUDIO_FS));

  // Sharper hits (high jerk) give a stronger attack: 30% at jerk = 0, 100% at jerk = 1
  float high_gain = high_level * impact_speed * (0.3f + 0.7f * jerk);
  float low_gain  = low_level  * impact_speed;

  // The audio DMA callback reads this voice, so update it atomically.
  __disable_irq();
  c_sound.data = drum->data;
  c_sound.len = drum->len;
  c_sound.pos = 0;
  c_sound.gain = impact_speed;
  c_sound.Ep_high = 1.0f;
  c_sound.high_decay = high_decay;
  c_sound.Ep_low = 1.0f;
  c_sound.low_decay = low_decay;
  c_sound.high_gain = high_gain;
  c_sound.low_gain = low_gain;
  c_sound.active = 1;
  __enable_irq();
}

static void CYMBAL_fill(int16_t *audio_buf, uint32_t n) {
  volatile c_sound_t *vc = &c_sound;

  for (uint32_t i = 0; i < n; i++) {
    // Checks if there is sound left to play
    if (!vc->active) {
      audio_buf[i] = 0;
      continue;
    }

    // Recorded sample, until it runs out
    float y = 0.0f;
    if (vc->pos < vc->len) {
      y += vc->gain * (float)vc->data[vc->pos];
      vc->pos++;
    }

    // Two noise layers: a new random value every sample, each faded by its own envelope
    float noise = 2.0f * (float)rand() / (float)RAND_MAX - 1.0f;   // random value in [-1, 1]
    y += (vc->high_gain * vc->Ep_high + vc->low_gain * vc->Ep_low) * noise;

    // Keeps track of the exponential decays
    vc->Ep_high *= vc->high_decay;
    vc->Ep_low  *= vc->low_decay;

    // Done once the sample has ended and both noise layers have faded out
    if (vc->pos >= vc->len && vc->Ep_high < CYM_OFF_LEVEL && vc->Ep_low < CYM_OFF_LEVEL) {
      vc->active = 0;
    }

    // Mix and clip to the int16 range so loud hits don't wrap around
    if (y >  32767.0f) y =  32767.0f;
    if (y < -32768.0f) y = -32768.0f;
    audio_buf[i] = (int16_t)y;
  }
}

#define AUDIO_HALF 128  
static int16_t audio_buf[2 * AUDIO_HALF];
static const drum_t *volatile active_drum = NULL;

static volatile HAL_StatusTypeDef sai_dma_status = HAL_ERROR;
static volatile uint32_t sai_half_cb = 0, sai_full_cb = 0;     
static volatile int16_t  audio_peak  = 0;                   

static void play(const drum_t *drum, float jerk, float strike_a, float impact_v ) {
  static uint8_t audio_started = 0;

  if (!audio_started) {
    memset(audio_buf, 0, sizeof(audio_buf));
    sai_dma_status = HAL_SAI_Transmit_DMA(&hsai_BlockA1, (uint8_t *)audio_buf, 2 * AUDIO_HALF);
    if (sai_dma_status != HAL_OK) {
      return;   // reported by the AUDIO_TEST print; retried on the next play()
    }
    audio_started = 1;
  }

  // Set up the voice for this drum's synthesis type
  if (drum == &drum_kick || drum == &drum_mid_tom) {
    KICK_AND_TOMS(drum, impact_v, strike_a);
  } else if (drum == &drum_snare) {
    SNARE(drum, impact_v, strike_a, jerk);
  } else if (drum == &drum_closed_hat || drum == &drum_crash) {
    CYMBAL(drum, impact_v, strike_a, jerk);
  } else {
    return;   // unknown drum: keep playing whatever was active
  }

  active_drum = drum;   // tell the DMA callbacks which renderer to use
}

// Render one half-buffer with the renderer that matches the last hit.
static void audio_fill(int16_t *out, uint32_t n) {
  const drum_t *drum = active_drum;

  if (drum == &drum_kick || drum == &drum_mid_tom) {
    KICK_AND_TOMS_fill(out, n);
  } else if (drum == &drum_snare) {
    SNARE_fill(out, n);
  } else if (drum == &drum_closed_hat || drum == &drum_crash) {
    CYMBAL_fill(out, n);
  } else {
    memset(out, 0, n * sizeof(int16_t));
  }

  // Debug: track the loudest sample, to tell "renders silence" from "never runs"
  for (uint32_t i = 0; i < n; i++) {
    int16_t a = (out[i] < 0) ? (int16_t)-out[i] : out[i];
    if (a > audio_peak) audio_peak = a;
  }
}

void HAL_SAI_TxHalfCpltCallback(SAI_HandleTypeDef *hsai) {
  if (hsai->Instance != SAI1_Block_A) return;
  sai_half_cb++;
  audio_fill(&audio_buf[0], AUDIO_HALF);            // first half just finished playing
}

void HAL_SAI_TxCpltCallback(SAI_HandleTypeDef *hsai) {
  if (hsai->Instance != SAI1_Block_A) return;
  sai_full_cb++;
  audio_fill(&audio_buf[AUDIO_HALF], AUDIO_HALF);   // second half just finished playing
}

// These are arbitrary constants
#define VMIN 0.25f // may need to calibrate these 
#define VMAX 4.5f // may need to calibrate this 
#define EPSILON 1e-6f
#define JMIN 350.0f // may need to calibrate this
#define JMAX 6500.0f // may need to calibrate this


static void sythesis_generator(const drum_t *drum, vec3_t *v_impact, const vec3_t *j_impact) {

  // Impact speed
  float speed = sqrtf(v_impact->x * v_impact->x + v_impact->y * v_impact->y + v_impact->z * v_impact->z);
  float v = (speed - (float)VMIN) / ((float)VMAX - (float)VMIN);

  if (v < 0.0f) v = 0.0f;
  if (v > 1.0f) v = 1.0f;

  // Strike Angle
  const float epsilon = 1e-6f;
  float v_impact_mag = sqrtf(v_impact->x * v_impact->x + v_impact->y * v_impact->y + v_impact->z * v_impact->z);
  float eta = fabsf(v_impact->z) / (v_impact_mag + epsilon);

  // Impact Jerk
  float j_mag = sqrtf(j_impact->x * j_impact->x + j_impact->y * j_impact->y + j_impact->z * j_impact->z);
  float kappa = (j_mag - (float)JMIN) / ((float)JMAX - (float)JMIN);

  if (kappa < 0.0f) kappa = 0.0f;
  if (kappa > 1.0f) kappa = 1.0f;

  play(drum, kappa, eta, v);
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_ESP_reciever */
/**
  * @brief  Function implementing the ESPRead thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_ESP_reciever */
void ESP_reciever(void *argument)
{
  /* USER CODE BEGIN 5 */
  // Start UART reception. From here on the hardware does the intake: DMA fills
  // rx_dma in a circle and HAL_UARTEx_RxEventCallback parses each frame into imuQueue.
  if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma, sizeof(rx_dma)) != HAL_OK) {
    Error_Handler();
  }
  /* Infinite loop */
  for(;;)
  {
    // Nothing to do here: reception runs in the interrupt. The task just sleeps.
    // rx_bytes / rx_good / rx_bad keep counting and can be watched in the debugger.
    osDelay(1000);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_comp_trans */
/**
* @brief Function implementing the compute_trans thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_comp_trans */
void comp_trans(void *argument)
{
  /* USER CODE BEGIN comp_trans */
  imu_msg_t msg; // filled in by osMessageQueueGet below
  /*
  Resetting these back to zero is how calibration mode would work add a function here
  */
  q_t quartenion = {.qw = 1.0f, .qx = 0.0f, .qy = 0.0f, .qz = 0.0f};

  // Previous world-frame acceleration (m/s²), from the last loop iteration
  vec3_t accel_prev = {.x = 0.0f, .y = 0.0f, .z = 0.0f};

  // Previous world-frame velocity (m/s), from the last loop iteration
  vec3_t vel = {.x = 0.0f, .y = 0.0f, .z = 0.0f};

  // Previous world-frame position (m), from the last loop iteration
  vec3_t pos = {.x = 0.0f, .y = 0.0f, .z = 0.0f};

  // Mahony filter integral term (gyro bias estimate, rad/s)
  vec3_t mahony_e_int = {.x = 0.0f, .y = 0.0f, .z = 0.0f};

  // Consecutive "still" samples seen, for the zero-velocity reset
  uint32_t still_count = 0;

  // Sensor corrections (fixed defaults; no calibration step)
  vec3_t gyro_bias = {0};         // gyro reading at rest, set by the startup calibration

  // Gravity magnitude as THIS sensor measures it (m/s²), averaged at startup
  float g_local = 9.80665f; 
  g_cal_t g_cal = {0};
  int g_ready = 0;     
  float accel_scale = 1.0f;
  vec3_t impact_velocity =  {.x = 0.0f, .y = 0.0f, .z = 0.0f};

  // Previous accel magnitude (m/s²), for jerk. Starts at 1 g, which is what a_mag
  // reads at rest, so the first sample after calibration doesn't produce a fake jerk spike.
  float a_mag_prev = 9.80665f;

  drum_kick.data  = (const int16_t *)kick;
  drum_kick.len   = kick_len / 2;
  drum_kick.drum_id = "kick";

  drum_snare.data = (const int16_t *)snare;
  drum_snare.len  = snare_len / 2;
  drum_snare.drum_id = "snare";

  drum_closed_hat.data = (const int16_t *)closed_hat;
  drum_closed_hat.len  = closed_hat_len / 2;
  drum_closed_hat.drum_id = "closed_hat";

  drum_mid_tom.data = (const int16_t *)mid_tom;
  drum_mid_tom.len  = mid_tom_len / 2;
  drum_mid_tom.drum_id = "mid_tom";

  drum_crash.data = (const int16_t *)crash;
  drum_crash.len  = crash_len / 2;
  drum_crash.drum_id = "crash";

#if AUDIO_TEST
  // ---- Startup audio test: runs once, before the IMU loop, no ESP needed ----
  // 1) Raw kick with the blocking call: checks SAI + wiring + amp.
  //    Must come BEFORE any play(), which starts the DMA stream.
  play_raw(&drum_kick);
  osDelay(500);

  // 2) Synthesized hard kick through the DMA path: checks DMA, callbacks, fill, synthesis.
  //    Straight down at VMAX (v = 1, eta = 1), jerk JMAX (kappa = 1).
  vec3_t test_v = { .x = 0.0f, .y = 0.0f, .z = -VMAX };
  vec3_t test_j = { .x = 0.0f, .y = 0.0f, .z =  JMAX };
  sythesis_generator(&drum_kick, &test_v, &test_j);
  osDelay(1000);   // let it ring out before the IMU loop starts
#endif

  /* Infinite loop */
  for(;;)
  {
    // Consider adding a six position calibration mode.

    if (osMessageQueueGet(imuQueue, &msg, NULL, osWaitForever) == osOK)
    {
      const float GYRO_RAD_PER_COUNT = (1.0f / 16.4f) * (3.14159265f / 180.0f);
      float gx_rad_s = msg.gx * GYRO_RAD_PER_COUNT;
      float gy_rad_s = msg.gy * GYRO_RAD_PER_COUNT;
      float gz_rad_s = msg.gz * GYRO_RAD_PER_COUNT;

      // Meters per second squared (±16 g range: 2048 counts per g)
      float ax_ms2 = msg.ax / 2048.0f * 9.80665f;
      float ay_ms2 = msg.ay / 2048.0f * 9.80665f;
      float az_ms2 = msg.az / 2048.0f * 9.80665f;

      // Remvoes the g bias on start up, will later be chagne to use button
      if (!g_ready) {
        g_ready = calibrate_g_local(&g_cal, ax_ms2, ay_ms2, az_ms2,
                                    gx_rad_s, gy_rad_s, gz_rad_s,
                                    &g_local, &gyro_bias);
        if (g_ready) {
          float g_measured = g_local;
          accel_scale = 9.80665f / g_measured;
          g_local = 9.80665f;
        }
        continue;
      }

      // Track the gyro bias as temperature changes, only while the stick is still
      if (still_count >= ZUPT_SAMPLES) {
        temperature_correction(&gyro_bias, gx_rad_s, gy_rad_s, gz_rad_s);
      }

      /**********************************
      Gyroscope and Orientation Filtering
      ***********************************/
      // Apply the scale correction to this sample
      ax_ms2 *= accel_scale;
      ay_ms2 *= accel_scale;
      az_ms2 *= accel_scale;

      // Remove the gyro bias so "still" really reads ~0 rad/s
      gx_rad_s -= gyro_bias.x;
      gy_rad_s -= gyro_bias.y;
      gz_rad_s -= gyro_bias.z;

      // (Mahony filter) so roll/pitch don't drift. Updates quartenion in place.
      mahony_update(&quartenion, &mahony_e_int,
                    gx_rad_s, gy_rad_s, gz_rad_s,
                    ax_ms2, ay_ms2, az_ms2, g_local);

      /**********************************
      Linear Acceleration and Normalization
      ***********************************/
      vec3_t a_world = normalise_acceleration(&quartenion, ax_ms2, ay_ms2, az_ms2, g_local);

      // Reset parameters when still to prevent drift
      float g_mag = sqrtf(gx_rad_s * gx_rad_s + gy_rad_s * gy_rad_s + gz_rad_s * gz_rad_s);
      float a_mag = sqrtf(ax_ms2 * ax_ms2 + ay_ms2 * ay_ms2 + az_ms2 * az_ms2);

      if (zupt_detect(g_mag, a_mag, g_local, &still_count)) {
        impact_velocity.x = vel.x;
        impact_velocity.y = vel.y;
        impact_velocity.z = vel.z;

        vel = (vec3_t){0};
        accel_prev = (vec3_t){0};
      } else {
        vec3_t old_v = vel;  // copy before vel is updated in place

        integrate_acceleration(&accel_prev, &a_world, &vel);

        integrate_velocity(&vel, &old_v, &pos);

        // Save the old acceleration
        accel_prev = a_world;
      }

      float jerk = (a_mag - a_mag_prev) * 500.0f;   // m/s³
      a_mag_prev = a_mag;                            // save for the next sample

      // ---- Crash velocity ramp: soft -> hard, played once ----
      // Each step scales speed and jerk together from just above VMIN/JMIN up to
      // VMAX/JMAX, so every synthesis parameter moves:
      //   louder (v), longer ring (crash tau grows with v), brighter + more noise (kappa)
      static uint8_t crash_ramp_done = 0;


      const float levels[] = { 0.15f, 0.40f, 0.70f, 1.00f };   // soft ... hard
      for (uint32_t k = 0; k < sizeof(levels) / sizeof(levels[0]); k++) {
        float t = levels[k];
        float speed = (float)VMIN + t * ((float)VMAX - (float)VMIN);   // m/s
        float jmag  = (float)JMIN + t * ((float)JMAX - (float)JMIN);   // m/s³

        // Straight down (eta = 1), so only strength changes between steps
        vec3_t test_v = { .x = 0.0f, .y = 0.0f, .z = -speed };
        vec3_t test_j = { .x = 0.0f, .y = 0.0f, .z =  jmag  };
        sythesis_generator(&drum_crash, &test_v, &test_j);

        char line[80];
        int len = snprintf(line, sizeof(line), "Played Crash: %ld\n", (long)levels[k]);
        HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);

        // Harder crashes ring longer, so wait longer before the next step
        osDelay(2500 + (uint32_t)(2500.0f * t));
      }

      for (uint32_t k = 0; k < sizeof(levels) / sizeof(levels[0]); k++) {
        float t = levels[k];
        float speed = (float)VMIN + t * ((float)VMAX - (float)VMIN);   // m/s
        float jmag  = (float)JMIN + t * ((float)JMAX - (float)JMIN);   // m/s³

        // Straight down (eta = 1), so only strength changes between steps
        vec3_t test_v = { .x = 0.0f, .y = 0.0f, .z = -speed };
        vec3_t test_j = { .x = 0.0f, .y = 0.0f, .z =  jmag  };
        sythesis_generator(&drum_kick, &test_v, &test_j);

        char line[80];
        int len = snprintf(line, sizeof(line), "Played Kick: %ld\n", (long)levels[k]);
        HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);

        // Harder crashes ring longer, so wait longer before the next step
        osDelay(2500 + (uint32_t)(2500.0f * t));
      }

      for (uint32_t k = 0; k < sizeof(levels) / sizeof(levels[0]); k++) {
        float t = levels[k];
        float speed = (float)VMIN + t * ((float)VMAX - (float)VMIN);   // m/s
        float jmag  = (float)JMIN + t * ((float)JMAX - (float)JMIN);   // m/s³

        // Straight down (eta = 1), so only strength changes between steps
        vec3_t test_v = { .x = 0.0f, .y = 0.0f, .z = -speed };
        vec3_t test_j = { .x = 0.0f, .y = 0.0f, .z =  jmag  };
        sythesis_generator(&drum_closed_hat, &test_v, &test_j);

        char line[80];
        int len = snprintf(line, sizeof(line), "Played Close Hat: %ld\n", (long)levels[k]);
        HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);

        // Harder crashes ring longer, so wait longer before the next step
        osDelay(2500 + (uint32_t)(2500.0f * t));
      }

      for (uint32_t k = 0; k < sizeof(levels) / sizeof(levels[0]); k++) {
        float t = levels[k];
        float speed = (float)VMIN + t * ((float)VMAX - (float)VMIN);   // m/s
        float jmag  = (float)JMIN + t * ((float)JMAX - (float)JMIN);   // m/s³

        // Straight down (eta = 1), so only strength changes between steps
        vec3_t test_v = { .x = 0.0f, .y = 0.0f, .z = -speed };
        vec3_t test_j = { .x = 0.0f, .y = 0.0f, .z =  jmag  };
        sythesis_generator(&drum_mid_tom, &test_v, &test_j);

        char line[80];
        int len = snprintf(line, sizeof(line), "Played Mid Tom: %ld\n", (long)levels[k]);
        HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);

        // Harder crashes ring longer, so wait longer before the next step
        osDelay(2500 + (uint32_t)(2500.0f * t));
      }


      for (uint32_t k = 0; k < sizeof(levels) / sizeof(levels[0]); k++) {
        float t = levels[k];
        float speed = (float)VMIN + t * ((float)VMAX - (float)VMIN);   // m/s
        float jmag  = (float)JMIN + t * ((float)JMAX - (float)JMIN);   // m/s³

        // Straight down (eta = 1), so only strength changes between steps
        vec3_t test_v = { .x = 0.0f, .y = 0.0f, .z = -speed };
        vec3_t test_j = { .x = 0.0f, .y = 0.0f, .z =  jmag  };
        sythesis_generator(&drum_snare, &test_v, &test_j);

        char line[80];
        int len = snprintf(line, sizeof(line), "Played Snare: %ld\n", (long)levels[k]);
        HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);

        // Harder crashes ring longer, so wait longer before the next step
        osDelay(2500 + (uint32_t)(2500.0f * t));
      }





      // One line per packet: world accel (should be ~0 at rest if calibration is right)
      // and position, as integer mm/s² and mm (newlib-nano printf has no %f)
      // char line[80];
      // int len = snprintf(line, sizeof(line), "a_mm_s2=(%ld,%ld,%ld) pos_mm=(%ld,%ld,%ld)\r\n",
      //   (long)(a_world.x * 1000.0f), (long)(a_world.y * 1000.0f), (long)(a_world.z * 1000.0f),
      //   (long)(pos.x * 1000.0f), (long)(pos.y * 1000.0f), (long)(pos.z * 1000.0f));
      // HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);

      // TODO: hit detection using a_world / pos, then play the drum, e.g.
      // play_drum(DRUM_KICK);
    }
  }
  /* USER CODE END comp_trans */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM2 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM2)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
