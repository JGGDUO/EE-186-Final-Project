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
#include <math.h>
#include <stdbool.h>
#include "drum_samples.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  char id;
  uint8_t calib_int;
  int16_t ax, ay, az, gx, gy, gz;
} imu_msg_t;
// g_x, g_y, g_z are bias values that make sure to get rid of any noise from imu gyro
typedef struct
{
  char id;
  float pitch, yaw, roll, g_x, g_y, g_z;
} imu_calib;

// Attitude state, adapted from the drone code. Works in raw counts and deg/s.
typedef struct
{
  float roll;    // degrees, fused
  float pitch;   // degrees, fused
  float yaw;     // degrees, integrated yawRate (drifts, no magnetometer), reset on CAL
  float yawRate;  // deg/s, bias-corrected
  float rollRate; // deg/s, bias-corrected, positive = downstroke on current mounting
  float gyroBiasX, gyroBiasY, gyroBiasZ; // raw gyro counts, from the flat-table bias
  float accelOffX, accelOffY, accelOffZ; // raw counts, kept at 0 (zero comes from CAL pose)
  float restMag;                          // raw counts, |a| measured during CAL (our "1 g")
  float roll0, pitch0;                    // zero captured at the end of CAL
  uint32_t lastTick;                      // osKernelGetTickCount() of the last update
  bool ready;                             // true once CAL has seeded the filter
} attitude_t;

typedef struct
{
  imu_calib update;
  attitude_t att;
  uint16_t print_div;
  int32_t max_gz;
  int32_t min_gz;
  int32_t max_gx;
  int32_t min_gx;
  int32_t max_gy;
  int32_t min_gy;
  int32_t sum_ax;
  int32_t sum_ay;
  int32_t sum_az;
  int32_t sum_gx;
  int32_t sum_gy;
  int32_t sum_gz;
  int16_t bias_times;
  int16_t calib_counter;
  bool calib;
  bool bias;
  bool bias_comp;
  uint8_t stroke_state;   // 0 ready, 1 swinging down, 2 braking, 3 waiting for lift
  float peak_rate;        // deg/s, fastest rate this stroke
  uint8_t peak_strength;  // largest strength_calc() while braking
  uint32_t brake_tick;    // tick when braking started
  uint32_t last_hit_tick; // tick of the last hit that was sent
} stick_state;

typedef struct
{
  const int16_t *data;
  uint32_t len;
} drum_t;
// drum_t kick, snare, closed_hat, mid_tom, crash;

typedef struct
{
  uint8_t drum;
  uint8_t velocity;
  char id;
} hit_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// Complementary filter settings from the drone code
#define ALPHA 0.98f        // baseline complementary filter weight (gyro trust)
// (GRAVITY removed: the rest magnitude is measured per stick during CAL, see att.restMag)
#define ACCEL_TRUST_K 3.0f // higher K = distrust accel faster
#define PI_F 3.14159265f
#define RAD2DEG (180.0f / PI_F)
#define GYRO_LSB_PER_DPS 16.4f // +-2000 dps full scale
#define PRINT_EVERY 15         // print every Nth fused sample per stick
#define MAX_DT_S 0.1f          // clamp dt so a stall cannot cause a huge jump
// Stroke detection
#define SWING_DPS       100.0f // rate that counts as a downstroke
#define BRAKE_FRACTION  0.70f  // braking once rate <= 70% of the fastest rate
#define LIFT_DPS        -20.0f // stick coming back up, ready for the next stroke
#define BRAKE_WINDOW_MS 100U   // a stop must reach 1.10 g within this, or no hit
#define HIT_LOCKOUT_MS  120U   // minimum time between hits
#define MS_TO_TICKS(ms) ((uint32_t)(ms) * osKernelGetTickFreq() / 1000U)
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
    .priority = (osPriority_t)osPriorityNormal,
};
/* Definitions for compute_trans */
osThreadId_t compute_transHandle;
const osThreadAttr_t compute_trans_attributes = {
    .name = "compute_trans",
    .stack_size = 512 * 4,
    .priority = (osPriority_t)osPriorityAboveNormal,
};
/* USER CODE BEGIN PV */
static uint8_t rx_dma[128];
static uint16_t rx_last;
static osMessageQueueId_t imuQueue;
static volatile uint32_t rx_bytes, rx_good, rx_bad; // debug counters
volatile static uint8_t press_flag[2] = {0, 0};
static imu_msg_t rx_latest;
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
// Compute roll & pitch (degrees) from the gravity vector.
static void readAccelAngles(attitude_t *att, float ax_in, float ay_in, float az_in, float *rollAcc, float *pitchAcc)
{
  // apply the offset / level-trim calibration
  float ax = ax_in - att->accelOffX;
  float ay = ay_in - att->accelOffY;
  float az = az_in - att->accelOffZ;
  *rollAcc = atan2f(ay, az) * RAD2DEG;
  *pitchAcc = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;
}

// Integrate gyro, fuse with accel. Updates att->roll, att->pitch, att->yawRate, att->yaw.
// Inputs are raw counts. Angles from atan2 do not care about accel units, and the
// gyro is converted counts -> deg/s here.
static void updateAttitude(attitude_t *att, float ax_in, float ay_in, float az_in,
                           float gx_in, float gy_in, float gz_in, float dt)
{
  // --- accelerometer angles (absolute reference) ---
  float rollAcc, pitchAcc;
  readAccelAngles(att, ax_in, ay_in, az_in, &rollAcc, &pitchAcc);

  // --- gyro rates, bias-corrected, in deg/s ---
  att->rollRate = (gx_in - att->gyroBiasX) / GYRO_LSB_PER_DPS;
  float pitchRate = (gy_in - att->gyroBiasY) / GYRO_LSB_PER_DPS;
  att->yawRate = (gz_in - att->gyroBiasZ) / GYRO_LSB_PER_DPS;

  // --- yaw: plain integration, wrapped to +-180 ---
  att->yaw += att->yawRate * dt;
  if (att->yaw > 180.0f) att->yaw -= 360.0f;
  if (att->yaw < -180.0f) att->yaw += 360.0f;

  // --- dynamic accel trust ---
  float ax = ax_in - att->accelOffX;
  float ay = ay_in - att->accelOffY;
  float az = az_in - att->accelOffZ;
  float accelMag = sqrtf(ax * ax + ay * ay + az * az);
  float magError = fabsf(accelMag - att->restMag) / att->restMag; // 0 at rest
  float scaled = magError * ACCEL_TRUST_K;
  if (scaled < 0.0f) scaled = 0.0f;
  if (scaled > 1.0f) scaled = 1.0f;
  float trust = 1.0f - scaled;
  float effAlpha = 1.0f - (1.0f - ALPHA) * trust; // ->1.0 when distrusted

  // --- complementary filter with adaptive weight ---
  att->roll = effAlpha * (att->roll + att->rollRate * dt) + (1.0f - effAlpha) * rollAcc;
  att->pitch = effAlpha * (att->pitch + pitchRate * dt) + (1.0f - effAlpha) * pitchAcc;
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
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_SAI1 | RCC_PERIPHCLK_ADC;
  PeriphClkInit.Sai1ClockSelection = RCC_SAI1CLKSOURCE_PLLSAI1;
  PeriphClkInit.AdcClockSelection = RCC_ADCCLKSOURCE_PLLSAI1;
  PeriphClkInit.PLLSAI1.PLLSAI1Source = RCC_PLLSOURCE_MSI;
  PeriphClkInit.PLLSAI1.PLLSAI1M = 1;
  PeriphClkInit.PLLSAI1.PLLSAI1N = 41;
  PeriphClkInit.PLLSAI1.PLLSAI1P = RCC_PLLP_DIV4;
  PeriphClkInit.PLLSAI1.PLLSAI1Q = RCC_PLLQ_DIV2;
  PeriphClkInit.PLLSAI1.PLLSAI1R = RCC_PLLR_DIV8;
  PeriphClkInit.PLLSAI1.PLLSAI1ClockOut = RCC_PLLSAI1_SAI1CLK | RCC_PLLSAI1_ADC1CLK;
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
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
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
  GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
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
  GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PE7 PE8 PE9 PE10
                           PE11 PE12 PE13 */
  GPIO_InitStruct.Pin = GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PE14 PE15 */
  GPIO_InitStruct.Pin = GPIO_PIN_14 | GPIO_PIN_15;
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
  GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_15;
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
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : PD14 PD15 */
  GPIO_InitStruct.Pin = GPIO_PIN_14 | GPIO_PIN_15;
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
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF12_SDMMC1;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_10;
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
  GPIO_InitStruct.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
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

static HAL_StatusTypeDef packer_helper(uint8_t stick_id, uint8_t strength){
  //data package with info about the strength of the stick as well as from whcih stick it was
  uint8_t strength_pkg[5] = {0xAA, 0xFF, stick_id, strength, stick_id + strength};
  int val = HAL_UART_Transmit(&huart2, strength_pkg, sizeof(strength_pkg), 10);
  return val;
}

static uint8_t strength_calc(int16_t acc_x, int16_t acc_y, int16_t acc_z){
  float square_x = powf((acc_x/2048.0f), 2.0f);
  float square_y = powf((acc_y/2048.0f), 2.0f);
  float square_z = powf((acc_z - 200)/2130.0f, 2.0f);
  float value = sqrtf(square_y + square_z + square_x);
  float strength = 0.0f;
  if (value < 1.05f){
    return strength;
  }
  strength = 64.0f + 68.1f * (value - 1.15f);
  if (strength > 255.0f){
    return 255;
  } 
  //helps us round up for the strength value
  return (strength + 0.5);
}

// Returns a strength on the sample where a downstroke's sudden stop peaks, 0 otherwise.
// Must run after updateAttitude so att.rollRate and att.lastTick are current.
static uint8_t hit_detect(stick_state *s, const imu_msg_t *msg)
{
  float rate = s->att.rollRate;
  uint32_t now = s->att.lastTick;

  // Waiting for lift (item 4): no new stroke until the stick comes back up
  if (s->stroke_state == 3)
  {
    if (rate < LIFT_DPS)
    {
      s->stroke_state = 0;
    }
    return 0;
  }

  // Ready: a downstroke starts once the stick rotates down fast enough
  if (s->stroke_state == 0)
  {
    if (rate > SWING_DPS)
    {
      s->stroke_state = 1;
      s->peak_rate = rate;
    }
  }

  // Swinging down: track the fastest rate, then watch for braking
  if (s->stroke_state == 1)
  {
    if (rate > s->peak_rate)
    {
      s->peak_rate = rate;
    }
    else if (rate <= BRAKE_FRACTION * s->peak_rate)
    {
      s->stroke_state = 2;
      s->peak_strength = 0;
      s->brake_tick = now;
    }
  }

  // Braking (item 2): keep the largest k, send it once k starts to fall
  if (s->stroke_state == 2)
  {
    uint8_t k = strength_calc(msg->ax, msg->ay, msg->az);
    if (k > s->peak_strength)
    {
      s->peak_strength = k;
    }
    else if (k < s->peak_strength)
    {
      s->stroke_state = 3;
      if (now - s->last_hit_tick >= MS_TO_TICKS(HIT_LOCKOUT_MS))
      {
        s->last_hit_tick = now;
        return s->peak_strength;
      }
    }
    else if (s->peak_strength == 0 && now - s->brake_tick >= MS_TO_TICKS(BRAKE_WINDOW_MS))
    {
      // Slow stop (item 3): never reached 1.10 g, so close the stroke silently
      s->stroke_state = 0;
    }
  }
  return 0;
}

static void parse_byte(uint8_t byte)
{
  // This is to know our previous button state
  static uint8_t prev_state[2] = {0, 0};
  static uint8_t state, n, sum, buf[sizeof(imu_msg_t)];
  switch (state)
  {
  case 0:
    if (byte == 0xAA)
      state = 1;
    break;
  case 1:
    if (byte == 0xFF)
    {
      state = 2;
      n = 0;
      sum = 0;
    }
    else if (byte != 0xAA)
      state = 0;
    break;
  case 2:
    buf[n++] = byte;
    sum += byte;
    if (n == sizeof(buf))
      state = 3;
    break;
  case 3:
    if (byte == sum)
    {
      if (buf[0] == 1 || buf[0] == 0)
      {
        osMessageQueuePut(imuQueue, buf, 0, 0);
        rx_latest = *(imu_msg_t *)buf;
        if (prev_state[rx_latest.id] == 0 && rx_latest.calib_int == 1)
        {
          press_flag[rx_latest.id] = 1;
        }
        prev_state[rx_latest.id] = rx_latest.calib_int;
        rx_good++;
      }
      else
      {
        // adds packets w/ bad id to counter
        rx_bad++;
      }
    }
    else
    {
      rx_bad++;
    }
    state = 0;
    break;
  }
}

// DMA half full, full, or idle.
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance != USART2)
    return;
  while (rx_last != Size % sizeof(rx_dma))
  {
    parse_byte(rx_dma[rx_last]);
    rx_bytes++;
    rx_last = (rx_last + 1) % sizeof(rx_dma);
  }
}

// restart reception after error
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART2)
    return;
  rx_last = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma, sizeof(rx_dma));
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
  HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma, sizeof(rx_dma));
  /* Infinite loop */
  for (;;)
  {
    osDelay(1000);
    char line[129];
    imu_msg_t m = rx_latest;
    int len = snprintf(line, sizeof(line), "bytes=%lu good=%lu bad=%lu id=%d a=(%d,%d,%d) g=(%d,%d,%d)\r\n",
                       rx_bytes, rx_good, rx_bad, m.id, m.ax, m.ay, m.az, m.gx, m.gy, m.gz);
    // HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);
    rx_bytes = rx_good = rx_bad = 0;
    // m.accel_x, m.accel_y, m.accel_z,
    // m.gyro_x, m.gyro_y, m.gyro_z,
    // m.mag_x, m.mag_y);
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
  imu_msg_t msg;

  // kick.data  = (const int16_t *)kick;   // read the bytes as 16-bit samples
  // kick.len   = kick_len / 2;            // the _len is in bytes; 2 bytes per sample

  // snare.data = (const int16_t *)snare;
  // snare.len  = snare_len / 2;

  // closed_hat.data = (const int16_t *)closed_hat;
  // closed_hat.len = closed_hat_len / 2;

  // mid_tom.data = (const int16_t *)mid_tom;
  // mid_tom.len = mid_tom_len / 2;

  // crash.data = (const int16_t *)crash;
  // crash.len = crash_len / 2;

  // We have to caluclate the difference between min and max of our bias
  // By checking it we avoid having a huge drift which can impact which zones we are hitting

  // Calculating sum in order to find average of our values
  int32_t ouput_counter = 0;
  static stick_state sticks[2];
  for (int i = 0; i < 2; i++){
    sticks[i].update.id = i;
    sticks[i].bias_times = 100;
    sticks[i].calib_counter = 100;
    sticks[i].max_gx = -32768;
    sticks[i].max_gy = -32768;
    sticks[i].max_gz = -32768;
    sticks[i].min_gx = 32768;
    sticks[i].min_gy = 32768;
    sticks[i].min_gz = 32768;
  }
  /* Infinite loop */
  for (;;)
  {
    //  HAL_SAI_Transmit_DMA(&hsai_BlockA1, (uint8_t *)kick.data, kick.len);
    // Blocks until a packet arrives, so lower-priority ESPRead gets CPU time
    if (osMessageQueueGet(imuQueue, &msg, NULL, osWaitForever) == osOK)
    {
      __NOP(); // process imu message
      /*if (ouput_counter % 15 == 0){
        char line[129];
        int len = snprintf(line, sizeof(line), "id=%d a=(%d,%d,%d) g=(%d,%d,%d)\r\n",
           msg.id, msg.ax, msg.ay, msg.az, msg.gx, msg.gy, msg.gz);
        HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);
      }
      ouput_counter ++;*/
      // Gyro Biasing (Flat on Table)
      stick_state *s = &sticks[msg.id];
      if (s->bias_times > 0)
      {
        s->sum_gx += msg.gx;
        s->sum_gy += msg.gy;
        s->sum_gz += msg.gz;
        if (msg.gx < s->min_gx)
        {
          s->min_gx = msg.gx;
        }
        if (msg.gx > s->max_gx)
        {
          s->max_gx = msg.gx;
        }
        if (msg.gy < s->min_gy)
        {
          s->min_gy = msg.gy;
        }
        if (msg.gy > s->max_gy)
        {
          s->max_gy = msg.gy;
        }
        if (msg.gz < s->min_gz)
        {
          s->min_gz = msg.gz;
        }
        if (msg.gz > s->max_gz)
        {
          s->max_gz = msg.gz;
        }

        s->bias_times--;
        s->bias = true;
      }

      // Gyro Bias and Calibration will be split in two parts, since our hand
      // has slight movements that will mess up our gyro bias over time
      // Gyro Bias sticks resting on flat surface
      if (s->bias && s->bias_times == 0)
      {
        int32_t diff_gy = s->max_gy - s->min_gy;
        int32_t diff_gx = s->max_gx - s->min_gx;
        int32_t diff_gz = s->max_gz - s->min_gz;
        if ((diff_gx <= 50 && diff_gy <= 50 && diff_gz <= 50))
        {
          s->update.g_x = (s->sum_gx / 100.0f);
          s->update.g_y = (s->sum_gy / 100.0f);
          s->update.g_z = (s->sum_gz / 100.0f);
          // Same units (raw counts) as the samples fed to updateAttitude
          s->att.gyroBiasX = s->update.g_x;
          s->att.gyroBiasY = s->update.g_y;
          s->att.gyroBiasZ = s->update.g_z;
          s->bias_comp = true;
          s->calib = true;
          s->bias = false;
        }
        else
        {
          s->sum_gx = 0;
          s->sum_gy = 0;
          s->sum_gz = 0;
          s->bias_times = 100;
          char line[129];
          int len = snprintf(line, sizeof(line), "bias retry: spread = (%ld, %ld, %ld)\r\n", diff_gx, diff_gy, diff_gz);
          HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);
        }
        s->max_gx = -32768;
        s->max_gy = -32768;
        s->max_gz = -32768;
        s->min_gx = 32768;
        s->min_gy = 32768;
        s->min_gz = 32768;

        s->sum_ax = 0;
        s->sum_ay = 0;
        s->sum_az = 0;
        s->calib_counter = 100;
      }

      if (press_flag[msg.id] == 1)
      {
        if (s->bias_comp)
        {
          s->sum_ax = 0;
          s->sum_ay = 0;
          s->sum_az = 0;
          s->calib_counter = 100;
          s->calib = true;
        }
        press_flag[msg.id] = 0;
      }
      // Check if we haven't calibrated to begin summing
      if (s->calib && s->calib_counter > 0)
      {
        s->sum_ax += msg.ax;
        s->sum_ay += msg.ay;
        s->sum_az += msg.az;
        s->calib_counter--;
      }

      if (s->calib && s->calib_counter == 0)
      {
        float avg_ax = (s->sum_ax / 100.0f);
        float avg_ay = (s->sum_ay / 100.0f);
        float avg_az = (s->sum_az / 100.0f);

        s->update.pitch = atan2f(-avg_ax, sqrtf(avg_ay * avg_ay + avg_az * avg_az)) * RAD2DEG;
        s->update.roll = atan2f(avg_ay, avg_az) * RAD2DEG;
        s->update.yaw = 0;

        // Seed the filter from this batch and store it as the zero
        s->att.accelOffX = 0.0f;
        s->att.accelOffY = 0.0f;
        s->att.accelOffZ = 0.0f;
        s->att.restMag = sqrtf(avg_ax * avg_ax + avg_ay * avg_ay + avg_az * avg_az);
        s->att.roll = s->update.roll;
        s->att.pitch = s->update.pitch;
        s->att.roll0 = s->update.roll;
        s->att.pitch0 = s->update.pitch;
        s->att.yaw = 0.0f;
        s->att.lastTick = osKernelGetTickCount();
        s->att.ready = (s->att.restMag > 1.0f); // guard against divide-by-zero
        s->print_div = 0;
        s->stroke_state = 0; // a stroke open during CAL can't fire afterward
        // each drum stick will need to calibrate independently of each other
        // ideally both are in the same position so similar values when calibrating
        char line[129];
        int len = snprintf(line, sizeof(line), "id=%d bias=(%d,%d,%d) pitch = %d roll = %d yaw = %d)\r\n",
                           s->update.id, (int)(s->update.g_x * 10), (int)(s->update.g_y * 10), (int)(s->update.g_z * 10),
                           (int)(s->update.pitch * 10), (int)(s->update.roll * 10), (int)(s->update.yaw * 10));
        HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);
        s->calib = false;
        // CAL feedback off for now
        // if (s->att.ready)
        // {
        //   packer_helper(msg.id, 200);
        // }
      }

      // Fused attitude: only once this stick is calibrated and not mid re-zero
      if (s->att.ready && !s->calib)
      {
        uint32_t now = osKernelGetTickCount();
        float dt = (float)(now - s->att.lastTick) / (float)osKernelGetTickFreq();
        s->att.lastTick = now;
        if (dt > MAX_DT_S)
          dt = MAX_DT_S;

        updateAttitude(&s->att, msg.ax, msg.ay, msg.az, msg.gx, msg.gy, msg.gz, dt);

        uint8_t hit = hit_detect(s, &msg);
        if (hit > 0)
        {
          packer_helper(msg.id, hit);
          char line[48];
          int len = snprintf(line, sizeof(line), "hit id=%d k=%u peak_rate=%d\r\n", msg.id, hit, (int)s->peak_rate);
          HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);
        }

        if (++s->print_div >= PRINT_EVERY)
        {
          s->print_div = 0;
          float rel_roll = s->att.roll - s->att.roll0;
          float rel_pitch = s->att.pitch - s->att.pitch0;
          char line[64];
          int len = snprintf(line, sizeof(line), "id=%d roll=%d pitch=%d yaw=%d\r\n",
                             msg.id, (int)(rel_roll * 10), (int)(rel_pitch * 10), (int)(s->att.yaw * 10));
          HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);
        }
      }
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
