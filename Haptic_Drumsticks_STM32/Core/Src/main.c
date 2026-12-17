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
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include "cmsis_os2.h"
#include "drum_samples.h"
#include "stm32l4r5xx.h"
#include "stm32l4xx_hal_uart.h"
#include <stdlib.h>
#include <string.h>
#include "FreeRTOS.h"   // taskENTER_CRITICAL / taskEXIT_CRITICAL for the haptic TX FIFO
#include "task.h"
#include "screen.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* HOSTTEST:BEGIN types */
// Generic Struct to keep track of 3 dimensions (declared first: stick_state uses it)
typedef struct {
  float x;
  float y;
  float z;
} vec3_t;

typedef struct
{
  char id;
  uint8_t calib_int;
  int16_t ax, ay, az, gx, gy, gz;
} imu_msg_t;

// Wire packets. Must match PROTOCOL.md v2 (little-endian, packed, own CRC in the last byte).
typedef struct __attribute__((packed)) {
  uint8_t stick_id;          // 0 = left, 1 = right
  uint8_t seq;               // +1 per packet from this stick, wraps 255 -> 0
  uint8_t buttons;           // bit0 = CAL button held (1 = pressed)
  int16_t ax, ay, az;        // raw MPU6050 counts, +-16 g range (2048 LSB/g)
  int16_t gx, gy, gz;        // raw MPU6050 counts, +-2000 dps range (16.4 LSB/dps)
  uint8_t crc;               // crc8 of bytes 0..14
} imu_pkt_t;
_Static_assert(sizeof(imu_pkt_t) == 16, "imu_pkt_t must be 16 bytes (PROTOCOL.md v2)");

typedef struct __attribute__((packed)) {
  uint8_t stick_id;          // which stick should buzz
  uint8_t drive;             // DRV2605L RTP byte, chosen by the STM32 (0x80 = off,
                             // 0xFF = full forward; never below 0x80)
  uint8_t duration_ms;       // buzz length; the stick writes PROTO_RTP_OFF after this
  uint8_t seq;               // +1 per haptic packet from the STM32, wraps
  uint8_t crc;               // crc8 of bytes 0..3
} haptic_pkt_t;
_Static_assert(sizeof(haptic_pkt_t) == 5, "haptic_pkt_t must be 5 bytes (PROTOCOL.md v2)");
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
  uint32_t lastTick;                     // osKernelGetTickCount() of the last update
  bool ready;                             // true once CAL has seeded the filter
} attitude_t;

typedef struct
{
  imu_calib update;
  attitude_t att;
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

  // Jerk of the stop: accel rise from braking start to its peak, over that time
  float brake_g;          // |a| in g when braking started
  float peak_g;           // largest |a| in g while braking
  uint32_t peak_tick;     // tick of that peak

  bool last_hit_inner;    // last hit was in the inner zone (for the both-sticks kick)
} stick_state;

typedef struct { 
  const int16_t *data; 
  uint32_t len; 
  char* drum_id;
} drum_t; // len in samples

drum_t drum_kick, drum_snare, drum_closed_hat, drum_mid_tom, drum_crash;
/* HOSTTEST:END types */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* HOSTTEST:BEGIN defines */
#define ADC_CONVERSIONS 1   // must match hadc1.Init.NbrOfConversion (checked at startup)
#define ADC_FULL_SCALE  4095.0f
// Complementary filter settings from the drone code
#define ALPHA 0.98f        // baseline complementary filter weight (gyro trust)
// (GRAVITY removed: the rest magnitude is measured per stick during CAL, see att.restMag)
#define ACCEL_TRUST_K 3.0f // higher K = distrust accel faster
#define PI_F 3.14159265f
#define RAD2DEG (180.0f / PI_F)
#define GYRO_LSB_PER_DPS 16.4f // +-2000 dps full scale
#define MAX_DT_S 0.1f          // clamp dt so a stall cannot cause a huge jump
#define YAW_RECENTER_TAU_S 20.0f  // slow pull of yaw back to center, seconds (bigger = slower)
#define ZONE_CENTER_DEG 25.0f     // |yaw| below this = center drum for each stick
#define ZONE_KICK_DEG 50.0f       // turned inward at least this far = kick (between center and this = snare/crash)
#define LEFT_STICK_ID 0           // stick id held in the left hand (other id = right hand)
#define YAW_POSITIVE_IS_LEFT 1    // 1 if yaw increases when the stick turns left; flip to 0 if kick fires on the wrong side

#define HIT_SAMPLE_DT  0.010f  // IMU sample period (s), minimum rise time for the jerk
// Stroke detection
#define SWING_DPS       80.0f // rate that counts as a downstroke
#define BRAKE_FRACTION  0.70f  // braking once rate <= 70% of the fastest rate
#define LIFT_DPS        -20.0f // stick coming back up, ready for the next stroke
#define HIT_MIN_G       1.10f  // minimum |a| (g) during the stop for it to count as a hit
#define BRAKE_WINDOW_MS 100U   // a stop must reach 1.10 g within this, or no hit
#define HIT_LOCKOUT_MS  120U   // minimum time between hits
#define MS_TO_TICKS(ms) ((uint32_t)(ms) * osKernelGetTickFreq() / 1000U)
#define BOTH_HIT_WINDOW_MS 60U  // both sticks hitting the inner zone within this = kick

// Wire protocol. Must match PROTOCOL.md v2.
#define PROTO_STICK_LEFT   0
#define PROTO_STICK_RIGHT  1
#define PROTO_BTN_CAL      0x01
#define PROTO_RTP_OFF      0x80  // DRV2605L unsigned open-loop RTP: 0x80 = no drive
// Hit buzz, sized so even the lightest hit is clearly felt on the 10 mm 3 V coin ERM
// (it needs ~30-50 ms just to spin up, and little under ~50 % drive):
//   drive = 0xC0 + k/4 for hit strength k 1..255 -> 0xD0 (~63 %) at the 1.10 g threshold
//           (k = 64) up to 0xFF (100 %); k = 0 -> 0x80 (off). Never below 0x80.
//   duration_ms = 100 + k*60/255 -> ~115 ms at the threshold up to 160 ms for the hardest hit.
// Never 0 or 0xFF, so it can't look like a TESTING.md ECHO / BURST_START command.
#define HAPTIC_MIN_MS      100U
#define HAPTIC_MAX_MS      160U
#define HAPTIC_DRIVE(k)    ((uint8_t)((uint8_t)(k) == 0U ? PROTO_RTP_OFF : (0xC0U + ((uint8_t)(k) >> 2))))
#define HAPTIC_MS(k)       ((uint8_t)(HAPTIC_MIN_MS + ((uint32_t)(uint8_t)(k) * (HAPTIC_MAX_MS - HAPTIC_MIN_MS)) / 255U))
// UART frame: AA 55 type len payload[len] crc8(type, len, payload)
#define PROTO_SOF0         0xAA
#define PROTO_SOF1         0x55
#define PROTO_TYPE_IMU     0x01  // hub -> STM32, len 16
#define PROTO_TYPE_HAPTIC  0x02  // STM32 -> hub, len 5
#define PROTO_FRAME_OVERHEAD 5   // AA 55 type len ... crc
#define PROTO_HAPTIC_FRAME_LEN (PROTO_FRAME_OVERHEAD + sizeof(haptic_pkt_t)) // 10

#define IMU_QUEUE_LEN   32U    // imuQueue depth (both sticks at 100 Hz = 200 msgs/s)
#define HAPTIC_TXQ_LEN  4U     // haptic frames waiting while USART2 TX is busy

// On-target diagnostics (TESTING.md section 5). 1 = print one cumulative "STAT stm ..." line
// per second on LPUART1 (115200, ST-LINK VCP) and count per-stick RX, hits and drum plays.
// 0 = normal firmware, no extra counters, nothing printed.
#ifndef DIAG_STATS
#define DIAG_STATS 0
#endif
#define DIAG_STAT_LINE_MAX       512U  // STAT line buffer (a line with every counter at 2^32-1 fits)
#define DIAG_STAT_TX_TIMEOUT_MS  100U  // whole-line LPUART1 timeout (512 chars at 115200 = 45 ms)
/* HOSTTEST:END defines */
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
/* Definitions for screen */
osThreadId_t screenHandle;
const osThreadAttr_t screen_attributes = {
  .name = "screen",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* USER CODE BEGIN PV */
/* HOSTTEST:BEGIN vars */
static uint8_t rx_dma[128];
static uint16_t rx_last;
static osMessageQueueId_t imuQueue;
// USART2 RX debug counters (cumulative since boot, written only in the RX ISR or with it masked)
static volatile uint32_t rx_bytes;           // bytes fed to the parser
static volatile uint32_t rx_good;            // IMU frames that passed every check
static volatile uint32_t rx_crc_err;         // frame CRC (type+len+payload) failed
static volatile uint32_t rx_inner_crc_err;   // frame CRC ok, imu_pkt_t CRC (bytes 0..14) failed
static volatile uint32_t rx_bad_type;        // type/len pair other than IMU/16
static volatile uint32_t rx_bad_id;          // stick_id not 0 or 1
static volatile uint32_t rx_q_drop;          // imuQueue full, sample lost
static volatile uint32_t rx_seq_gap[2];      // per stick: number of seq gaps seen
static volatile uint32_t rx_seq_missing[2];  // per stick: total packets missing in those gaps
static volatile uint32_t rx_restarts;        // RX DMA (re)starts after a UART error
// USART2 TX (haptic) debug counters
static volatile uint32_t haptic_tx_sent;     // frames handed to HAL_UART_Transmit_IT
static volatile uint32_t haptic_tx_drop;     // frames dropped (FIFO full or HAL refused)

// ADC: DMA writes the latest conversion(s) here continuously
static volatile uint16_t ADC_buf[ADC_CONVERSIONS];
static float volume = 1.0f;                // 0.0 - 1.0, scales audio output
static volatile uint8_t press_flag[2] = {0, 0};
static imu_msg_t rx_latest;
#if DIAG_STATS
// Diagnostics only (DIAG_STATS=1). Index 0 = left stick (PROTO_STICK_LEFT), 1 = right.
static volatile uint32_t diag_rx[2];         // good IMU frames per stick (RX ISR)
static volatile uint32_t diag_hits[2];       // hits detected per stick (comp_trans)
// play() calls that started a voice, per drum (comp_trans). play_kick includes the
// both-sticks kick, which is also counted in diag_play_double.
static volatile uint32_t diag_play_kick, diag_play_snare, diag_play_hat, diag_play_tom, diag_play_crash;
static volatile uint32_t diag_play_double;   // both sticks hit the inner zone together -> kick
#endif
/* HOSTTEST:END vars */
// Screen: tick of the last sample each stick spent calibrating (gyro bias or CAL re-zero).
// Written by comp_trans, read by screen_task. A stick that stops sending stops counting
// after SCREEN_CAL_TIMEOUT_MS, so a missing stick can't leave "Calibrating" up forever.
static volatile uint32_t calib_tick[2];
static volatile uint8_t calib_seen[2];
#define SCREEN_CAL_TIMEOUT_MS 300U
#define SCREEN_PERIOD_MS      100U   // screen_task runs 10 times a second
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
void screen_task(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* HOSTTEST:BEGIN proto */
// CRC-8/SMBUS: poly 0x07, init 0x00, no reflection, no final XOR. Must match PROTOCOL.md v2.
// Check value: crc8("123456789", 9, 0) == 0xF4. Call with c = 0 (or a running CRC to continue).
static uint8_t crc8(const uint8_t *p, size_t n, uint8_t c)
{
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++)
      c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

// Wrap `len` payload bytes in a UART frame: AA 55 type len payload crc8(type..payload).
// `out` must hold len + PROTO_FRAME_OVERHEAD bytes. Returns the frame length.
static uint16_t proto_frame(uint8_t *out, uint8_t type, const void *payload, uint8_t len)
{
  out[0] = PROTO_SOF0;
  out[1] = PROTO_SOF1;
  out[2] = type;
  out[3] = len;
  memcpy(&out[4], payload, len);
  out[4 + len] = crc8(&out[2], (size_t)len + 2U, 0);
  return (uint16_t)(len + PROTO_FRAME_OVERHEAD);
}
/* HOSTTEST:END proto */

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

// Integrate gyro, fuse with accel. Updates att->roll, att->pitch, att->rollRate,
// att->yawRate and att->yaw. Complementary filter with dynamic accel trust (accel is
// ignored during swings and hits). Yaw is plain gyro integration (no magnetometer).
// Inputs are raw counts.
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

  // --- yaw: plain integration, wrapped to +-180 (drives the drum zones) ---
  att->yaw += att->yawRate * dt;
  if (att->yaw >  180.0f) att->yaw -= 360.0f;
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
  if (hadc1.Init.NbrOfConversion != ADC_CONVERSIONS)
  {
    Error_Handler();   // CubeMX conversion count changed: update ADC_CONVERSIONS to match
  }
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t*)ADC_buf, ADC_CONVERSIONS) != HAL_OK)
  {
    Error_Handler();
  }
  // dbg("\r\n=== Haptic Drumsticks receiver boot ===\r\n");
  // dbg("ESP link: USART2 @ %lu baud, debug: LPUART1 @ %lu baud\r\n",
  //     huart2.Init.BaudRate, hlpuart1.Init.BaudRate);
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  // dbgMutex = osMutexNew(NULL);   // goes with the dbg() prints, which are commented out (dbgMutex is not declared)
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  imuQueue = osMessageQueueNew(IMU_QUEUE_LEN, sizeof(imu_msg_t), NULL);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ESPRead */
  ESPReadHandle = osThreadNew(ESP_reciever, NULL, &ESPRead_attributes);

  /* creation of compute_trans */
  compute_transHandle = osThreadNew(comp_trans, NULL, &compute_trans_attributes);

  /* creation of screen */
  screenHandle = osThreadNew(screen_task, NULL, &screen_attributes);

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
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV128;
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
  hadc1.Init.DMAContinuousRequests = ENABLE;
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
  sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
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
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 15, 0);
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

/* HOSTTEST:BEGIN haptic */
/* --------------------------------------------------------------------------
 * Haptic TX to the hub (non-blocking). Frame: AA 55 02 05 <haptic_pkt_t> crc.
 * Frames wait in a small FIFO; HAL_UART_Transmit_IT sends one at a time from
 * haptic_tx_buf and HAL_UART_TxCpltCallback starts the next. The FIFO is touched
 * by the task only inside taskENTER_CRITICAL (masks USART2_IRQn, priority 5) and
 * otherwise only from USART2/DMA ISRs at priority 5, so the two never overlap.
 * -------------------------------------------------------------------------- */
static uint8_t haptic_txq[HAPTIC_TXQ_LEN][PROTO_HAPTIC_FRAME_LEN];
static volatile uint8_t haptic_txq_head;   // oldest queued frame
static volatile uint8_t haptic_txq_count;  // frames queued
static uint8_t haptic_tx_buf[PROTO_HAPTIC_FRAME_LEN]; // frame HAL is sending right now

// Start the next queued frame if USART2 TX is idle. Call only from a USART2-priority
// ISR or with interrupts masked by taskENTER_CRITICAL.
static void haptic_tx_kick(void)
{
  if (haptic_txq_count == 0U || huart2.gState != HAL_UART_STATE_READY)
    return;
  memcpy(haptic_tx_buf, haptic_txq[haptic_txq_head], PROTO_HAPTIC_FRAME_LEN);
  haptic_txq_head = (uint8_t)((haptic_txq_head + 1U) % HAPTIC_TXQ_LEN);
  haptic_txq_count--;
  if (HAL_UART_Transmit_IT(&huart2, haptic_tx_buf, PROTO_HAPTIC_FRAME_LEN) == HAL_OK)
    haptic_tx_sent++;
  else
    haptic_tx_drop++;
}

// Send a hit buzz to `stick_id` for hit strength k (task context only; never blocks).
// The STM32 picks the motor drive and length; the stick only plays them back.
static void haptic_send(uint8_t stick_id, uint8_t k)
{
  static uint8_t haptic_seq = 0;
  haptic_pkt_t pkt;
  uint8_t frame[PROTO_HAPTIC_FRAME_LEN];

  pkt.stick_id = stick_id;
  pkt.drive = HAPTIC_DRIVE(k);          // 0xC0 + k/4 (0x80 for k = 0)
  pkt.duration_ms = HAPTIC_MS(k);       // 100..160 ms, longer for harder hits
  pkt.seq = haptic_seq++;
  pkt.crc = crc8((const uint8_t *)&pkt, sizeof(pkt) - 1U, 0);
  (void)proto_frame(frame, PROTO_TYPE_HAPTIC, &pkt, (uint8_t)sizeof(pkt));

  taskENTER_CRITICAL();
  if (haptic_txq_count >= HAPTIC_TXQ_LEN)
  {
    haptic_tx_drop++;
  }
  else
  {
    uint8_t slot = (uint8_t)((haptic_txq_head + haptic_txq_count) % HAPTIC_TXQ_LEN);
    memcpy(haptic_txq[slot], frame, PROTO_HAPTIC_FRAME_LEN);
    haptic_txq_count++;
    haptic_tx_kick();
  }
  taskEXIT_CRITICAL();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART2)
    return;
  haptic_tx_kick(); // gState is already READY here, so the next frame can start
}
/* HOSTTEST:END haptic */

/* HOSTTEST:BEGIN strength */
static uint8_t strength_calc(int16_t acc_x, int16_t acc_y, int16_t acc_z){
  float square_x = powf((acc_x/2048.0f), 2.0f);
  float square_y = powf((acc_y/2048.0f), 2.0f);
  float square_z = powf((acc_z - 200)/2130.0f, 2.0f);
  float value = sqrtf(square_y + square_z + square_x);
  float strength = 0.0f;
  // Below HIT_MIN_G is not a hit (strength 0, no buzz); a stop at HIT_MIN_G gives the smallest buzz (64)
  if (value < HIT_MIN_G){
    return strength;
  }
  strength = 64.0f + 68.1f * (value - HIT_MIN_G);
  if (strength > 255.0f){
    return 255;
  } 
  //helps us round up for the strength value
  return (strength + 0.5);
}
/* HOSTTEST:END strength */

/* HOSTTEST:BEGIN parser */
/* --------------------------------------------------------------------------
 * USART2 RX parser (PROTOCOL.md v2 section 3). Runs in the RX ISR, one byte at a time.
 * States: SYNC0 (want AA) -> SYNC1 (want 55; AA keeps waiting) -> TYPE (must be 0x01)
 *         -> LEN (must be 16) -> PAYLOAD (16 bytes) -> CRC (crc8 of type+len+payload).
 * -------------------------------------------------------------------------- */
enum { RX_SYNC0 = 0, RX_SYNC1, RX_TYPE, RX_LEN, RX_PAYLOAD, RX_CRC };
static uint8_t rx_state = RX_SYNC0;   // reset by rx_restart() after a UART error

// A frame with a good frame CRC: check the inner packet, then hand it to comp_trans.
static void imu_frame_ok(const uint8_t *p)
{
  static uint8_t prev_btn[2] = {0, 0};  // previous CAL button state, for the press edge
  static uint8_t last_seq[2];
  static uint8_t seen[2] = {0, 0};
  imu_pkt_t pkt;

  if (crc8(p, sizeof(imu_pkt_t) - 1U, 0) != p[sizeof(imu_pkt_t) - 1U])
  {
    rx_inner_crc_err++;
    return;
  }
  memcpy(&pkt, p, sizeof(pkt));
  if (pkt.stick_id > PROTO_STICK_RIGHT)
  {
    rx_bad_id++;
    return;
  }
  uint8_t id = pkt.stick_id;

  // Sequence gaps per stick (debug only; the first packet from each stick is skipped)
  if (seen[id])
  {
    uint8_t missing = (uint8_t)(pkt.seq - last_seq[id] - 1U);
    if (missing != 0U)
    {
      rx_seq_gap[id]++;
      rx_seq_missing[id] += missing;
    }
  }
  seen[id] = 1;
  last_seq[id] = pkt.seq;

  imu_msg_t m = {0};
  m.id = (char)id;
  m.calib_int = (uint8_t)(pkt.buttons & PROTO_BTN_CAL);
  m.ax = pkt.ax;
  m.ay = pkt.ay;
  m.az = pkt.az;
  m.gx = pkt.gx;
  m.gy = pkt.gy;
  m.gz = pkt.gz;

  if (osMessageQueuePut(imuQueue, &m, 0, 0) != osOK)  // timeout 0: ISR-safe
  {
    rx_q_drop++;
  }
  rx_latest = m;
  if (prev_btn[id] == 0 && m.calib_int == 1)
  {
    press_flag[id] = 1;
  }
  prev_btn[id] = m.calib_int;
  rx_good++;
#if DIAG_STATS
  diag_rx[id]++;
#endif
}

static void parse_byte(uint8_t byte)
{
  static uint8_t n, crc, buf[sizeof(imu_pkt_t)];
  switch (rx_state)
  {
  case RX_SYNC0:
    if (byte == PROTO_SOF0)
      rx_state = RX_SYNC1;
    break;
  case RX_SYNC1:
    if (byte == PROTO_SOF1)
      rx_state = RX_TYPE;
    else if (byte != PROTO_SOF0)   // AA AA 55: keep waiting for the 55
      rx_state = RX_SYNC0;
    break;
  case RX_TYPE:
    if (byte == PROTO_TYPE_IMU)    // only IMU frames travel hub -> STM32
    {
      crc = crc8(&byte, 1, 0);
      rx_state = RX_LEN;
    }
    else
    {
      rx_bad_type++;
      rx_state = RX_SYNC0;
    }
    break;
  case RX_LEN:
    if (byte == sizeof(imu_pkt_t))
    {
      crc = crc8(&byte, 1, crc);
      n = 0;
      rx_state = RX_PAYLOAD;
    }
    else
    {
      rx_bad_type++;
      rx_state = RX_SYNC0;
    }
    break;
  case RX_PAYLOAD:
    buf[n++] = byte;
    crc = crc8(&byte, 1, crc);
    if (n == sizeof(buf))
      rx_state = RX_CRC;
    break;
  case RX_CRC:
    rx_state = RX_SYNC0;
    if (byte == crc)
      imu_frame_ok(buf);
    else
      rx_crc_err++;
    break;
  default:
    rx_state = RX_SYNC0;
    break;
  }
}

// DMA half full, full, or idle. In circular mode Size is the DMA write position
// (1..128): new bytes are rx_dma[rx_last .. Size-1]. Size == 128 means the DMA just
// wrote the last byte and wrapped, so walk to the end and leave rx_last at 0. HAL can
// also report Size == 128 for an idle line right at the wrap point after the TC event
// already handled it; then rx_last is already 0 == 128 % 128 and nothing is re-parsed.
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance != USART2)
    return;
  uint16_t end = (Size >= sizeof(rx_dma)) ? 0U : Size;
  while (rx_last != end)
  {
    parse_byte(rx_dma[rx_last]);
    rx_bytes++;
    rx_last = (uint16_t)((rx_last + 1U) % sizeof(rx_dma));
  }
}

// (Re)start circular RX from the top of rx_dma with a fresh parser.
// Call only when huart2.RxState == READY, from an ISR at USART2 priority or with
// interrupts masked by taskENTER_CRITICAL.
static void rx_restart(void)
{
  rx_last = 0;
  rx_state = RX_SYNC0;
  if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma, sizeof(rx_dma)) == HAL_OK)
    rx_restarts++;
}

// UART error. HAL ends the RX transfer (RxState -> READY) only for RX-side errors
// (overrun, framing, noise, parity, RX DMA error). TX has its own gState, so:
// restart RX only if it was torn down, and nudge the haptic FIFO only if TX is idle.
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART2)
    return;
  if (huart->RxState == HAL_UART_STATE_READY)
    rx_restart();
  haptic_tx_kick();
}
/* HOSTTEST:END parser */

/* HOSTTEST:BEGIN audio */
/* ==========================================================================
 * SOUND PROCESSING: drum samples -> SAI1 (I2S) via DMA
 * ========================================================================== */
#define AUDIO_FS        16000.0f
#define KICK_GAIN       0.75f  // new_kick sample peaks ~26k vs ~16k for the others; brings it in line
typedef struct {
  const int16_t *data;
  uint32_t len;
  float pos;
  float depth;
  float Ep, decay;
  float gain;
  uint8_t active;
} kt_sound_t;

// One voice per drum (0 = kick, 1 = mid tom) so the left stick's kick and the right
// stick's mid tom can ring at the same time instead of cutting each other off.
static volatile kt_sound_t kt_sound[2];

static void KICK_AND_TOMS(const drum_t *drum, float impact_speed, float strike_angle) {
  float f_base, df_max, tau;

  if (drum == &drum_kick) {
    f_base = 77.0f;
    df_max = 25.8f;
    tau = 0.035f;
  } else {
    f_base = 97.0f; df_max = 36.3f; tau = 0.060f;
  }
  float depth   = (df_max / f_base) * impact_speed * impact_speed * strike_angle;
  float e_decay = expf(-1.0f / (tau * AUDIO_FS));

  volatile kt_sound_t *vc = &kt_sound[(drum == &drum_kick) ? 0 : 1];
  __disable_irq();
  vc->data = drum->data;
  vc->len = drum->len;
  vc->pos = 0.0f;
  vc->depth = depth;
  vc->Ep = 1.0f;
  vc->decay = e_decay;
  vc->gain = impact_speed * ((drum == &drum_kick) ? KICK_GAIN : 1.0f);
  vc->active = (drum->len > 1);
  __enable_irq();
}

static void kt_voice_fill(volatile kt_sound_t *vc, float *mix, uint32_t n) {
  if (!vc->active) return;

  for (uint32_t i = 0; i < n; i++) {
    uint32_t position = (uint32_t)vc->pos;
    if (position + 1 >= vc->len) {
      vc->active = 0;
      return;
    }

    float frac = vc->pos - (float)position;
    float s0 = (float)vc->data[position];
    float s1 = (float)vc->data[position + 1];
    mix[i] += vc->gain * (s0 + frac * (s1 - s0));

    float rate = 1.0f + vc->depth * vc->Ep;
    vc->pos += rate;
    vc->Ep *= vc->decay;
  }
}

static void KICK_AND_TOMS_fill(float *mix, uint32_t n) {
  kt_voice_fill(&kt_sound[0], mix, n);
  kt_voice_fill(&kt_sound[1], mix, n);
}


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

  float depth   = (25.2f / 192.0f) * impact_speed * impact_speed * strike_angle;
  float decay = expf(-1.0f / (0.030f * AUDIO_FS));
  float wire_decay = expf(-1.0f / (0.120f * AUDIO_FS));
  float wire_gain = 12000.0f * impact_speed * (0.4f + 0.6f * jerk);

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

static void SNARE_fill(float *mix, uint32_t n) {
  volatile s_sound_t *vc = &s_sound;
  if (!vc->active) return;

  for (uint32_t i = 0; i < n; i++) {
    uint32_t position = (uint32_t)vc->pos;
    if (position + 1 >= vc->len) {
      vc->active = 0;
      return;
    }

    float frac = vc->pos - (float)position;
    float s0 = (float)vc->data[position];
    float s1 = (float)vc->data[position + 1];
    float shell = vc->gain * (s0 + frac * (s1 - s0));

    float noise = 2.0f * (float)rand() / (float)RAND_MAX - 1.0f;
    float wires = vc->wire_gain * vc->Ep_wire * noise;

    mix[i] += shell + wires;

    float rate = 1.0f + vc->depth * vc->Ep;
    vc->pos += rate;
    vc->Ep *= vc->decay;
    vc->Ep_wire *= vc->wire_decay;
  }
}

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

// One voice per cymbal (0 = closed hi-hat, 1 = crash) so the left stick's hi-hat and
// the right stick's crash can ring at the same time.
static volatile c_sound_t c_sound[2];

static void CYMBAL(const drum_t *drum, float impact_speed, float strike_angle, float jerk) {
  float high_tau, low_tau, high_level, low_level;

  if (drum == &drum_crash) {
    high_tau = 0.020f;
    low_tau  = 0.8f + (1.6f - 0.8f) * impact_speed;
    high_level = 8000.0f;
    low_level = 6000.0f;
  } else {
    high_tau = 0.008f;
    low_tau  = 0.045f;
    high_level = 8000.0f;
    low_level = 6000.0f;
  }

  low_tau *= (1.5f - 0.5f * strike_angle);

  float high_decay = expf(-1.0f / (high_tau * AUDIO_FS));
  float low_decay  = expf(-1.0f / (low_tau  * AUDIO_FS));

  float high_gain = high_level * impact_speed * (0.3f + 0.7f * jerk);
  float low_gain  = low_level  * impact_speed;

  volatile c_sound_t *vc = &c_sound[(drum == &drum_crash) ? 1 : 0];
  __disable_irq();
  vc->data = drum->data;
  vc->len = drum->len;
  vc->pos = 0;
  vc->gain = impact_speed;
  vc->Ep_high = 1.0f;
  vc->high_decay = high_decay;
  vc->Ep_low = 1.0f;
  vc->low_decay = low_decay;
  vc->high_gain = high_gain;
  vc->low_gain = low_gain;
  vc->active = 1;
  __enable_irq();
}

static void c_voice_fill(volatile c_sound_t *vc, float *mix, uint32_t n) {
  if (!vc->active) return;

  for (uint32_t i = 0; i < n; i++) {
    float y = 0.0f;
    if (vc->pos < vc->len) {
      y += vc->gain * (float)vc->data[vc->pos];
      vc->pos++;
    }

    float noise = 2.0f * (float)rand() / (float)RAND_MAX - 1.0f;
    y += (vc->high_gain * vc->Ep_high + vc->low_gain * vc->Ep_low) * noise;

    vc->Ep_high *= vc->high_decay;
    vc->Ep_low  *= vc->low_decay;

    mix[i] += y;

    if (vc->pos >= vc->len && vc->Ep_high < 1e-4f && vc->Ep_low < 1e-4f) {
      vc->active = 0;
      return;
    }
  }
}

static void CYMBAL_fill(float *mix, uint32_t n) {
  c_voice_fill(&c_sound[0], mix, n);
  c_voice_fill(&c_sound[1], mix, n);
}

#define AUDIO_HALF 128
static int16_t audio_buf[2 * AUDIO_HALF];

static HAL_StatusTypeDef sai_dma_status = HAL_ERROR;
static volatile uint32_t sai_half_cb = 0, sai_full_cb = 0;
static volatile int16_t  audio_peak  = 0;

static void play(const drum_t *drum, float jerk, float strike_a, float impact_v ) {
  static uint8_t audio_started = 0;

  if (!audio_started) {
    memset(audio_buf, 0, sizeof(audio_buf));
    sai_dma_status = HAL_SAI_Transmit_DMA(&hsai_BlockA1, (uint8_t *)audio_buf, 2 * AUDIO_HALF);
    if (sai_dma_status != HAL_OK) {
      return;
    }
    audio_started = 1;
  }

#if DIAG_STATS
  if (drum == &drum_kick) diag_play_kick++;
  else if (drum == &drum_snare) diag_play_snare++;
  else if (drum == &drum_closed_hat) diag_play_hat++;
  else if (drum == &drum_mid_tom) diag_play_tom++;
  else if (drum == &drum_crash) diag_play_crash++;
#endif

  if (drum == &drum_kick || drum == &drum_mid_tom) {
    KICK_AND_TOMS(drum, impact_v, strike_a);
  } else if (drum == &drum_snare) {
    SNARE(drum, impact_v, strike_a, jerk);
  } else if (drum == &drum_closed_hat || drum == &drum_crash) {
    CYMBAL(drum, impact_v, strike_a, jerk);
  }
}

static void audio_fill(int16_t *out, uint32_t n) {
  float mix[AUDIO_HALF] = {0};

  // Latest ADC reading -> volume (0.0 - 1.0), refreshed once per half-buffer
  volume = (float)ADC_buf[0] / ADC_FULL_SCALE;

  KICK_AND_TOMS_fill(mix, n);
  SNARE_fill(mix, n);
  CYMBAL_fill(mix, n);

  for (uint32_t i = 0; i < n; i++) {
    float y = volume * mix[i];
    if (y >  32767.0f) y =  32767.0f;
    if (y < -32768.0f) y = -32768.0f;
    out[i] = (int16_t)y;

    int16_t a = (out[i] < 0) ? (int16_t)-out[i] : out[i];
    if (a > audio_peak) audio_peak = a;
  }
}

void HAL_SAI_TxHalfCpltCallback(SAI_HandleTypeDef *hsai) {
  if (hsai->Instance != SAI1_Block_A) return;
  sai_half_cb++;
  audio_fill(&audio_buf[0], AUDIO_HALF);
}

void HAL_SAI_TxCpltCallback(SAI_HandleTypeDef *hsai) {
  if (hsai->Instance != SAI1_Block_A) return;
  sai_full_cb++;
  audio_fill(&audio_buf[AUDIO_HALF], AUDIO_HALF);
}
/* HOSTTEST:END audio */

// These are arbitrary constants
#define VMIN 0.25f // may need to calibrate these 
#define VMAX 2.5f // may need to calibrate this 
#define JMIN 350.0f // may need to calibrate this
#define JMAX 6500.0f // may need to calibrate this
const float distance = 0.5f;   // wrist (pivot) to tip, m: measure your stick

static void sythesis_generator(const drum_t *drum, const vec3_t *w_impact, const vec3_t *j_impact, const stick_state *s) {

  // Orientation in radians. Absolute angles (vs gravity), not relative to the CAL pose.
  // Yaw is not needed: speed and the vertical component don't depend on heading.
  float roll  = s->att.roll  / RAD2DEG;
  float pitch = s->att.pitch / RAD2DEG;

  float vtip_y =  w_impact->z * distance;
  float vtip_z = -w_impact->y * distance;

  float speed = sqrtf(vtip_y * vtip_y + vtip_z * vtip_z);
  float f_speed = (speed - (float)VMIN) / ((float)VMAX - (float)VMIN);

  if (f_speed < 0.0f) f_speed = 0.0f;
  if (f_speed > 1.0f) f_speed = 1.0f;


  float v_up = vtip_y * sinf(roll) * cosf(pitch) + vtip_z * cosf(roll) * cosf(pitch);

  const float epsilon = 1e-6f;
  float strike_a = fabsf(v_up) / (speed + epsilon);
  if (strike_a > 1.0f) strike_a = 1.0f;

  // Impact Jerk
  float j_mag = sqrtf(j_impact->x * j_impact->x + j_impact->y * j_impact->y + j_impact->z * j_impact->z);
  float jerk = (j_mag - (float)JMIN) / ((float)JMAX - (float)JMIN);

  if (jerk < 0.0f) jerk = 0.0f;
  if (jerk > 1.0f) jerk = 1.0f;

  play(drum, jerk, strike_a, f_speed);
}

/* ==========================================================================
 * Hit Detection Functions (stick XIAO ESP32-C3 -> hub ESP32 DevKit -> STM32)
 * ========================================================================== */
// Accel magnitude in g, same per-axis scaling as strength_calc
static float accel_g(const imu_msg_t *m)
{
  float x = m->ax / 2048.0f;
  float y = m->ay / 2048.0f;
  float z = (m->az - 200) / 2130.0f;
  return sqrtf(x * x + y * y + z * z);
}

// Returns a strength on the sample where a downstroke's sudden stop peaks, 0 otherwise.
// On that sample it also calls sythesis_generator for `drum`.
// Must run after updateAttitude so att.rollRate and att.lastTick are current.
static uint8_t hit_detect(stick_state *s, const imu_msg_t *msg, const drum_t *drum)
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

      // Starting point for the jerk
      s->brake_g = accel_g(msg);
      s->peak_g = s->brake_g;
      s->peak_tick = now;
    }
  }

  // Braking (item 2): keep the largest k, send it once k starts to fall
  if (s->stroke_state == 2)
  {
    uint8_t k = strength_calc(msg->ax, msg->ay, msg->az);

    // Track the accel peak (in g) and when it happened, for the jerk
    float g = accel_g(msg);
    if (g > s->peak_g)
    {
      s->peak_g = g;
      s->peak_tick = now;
    }

    if (k > s->peak_strength)
    {
      s->peak_strength = k;
    }
    else if (k < s->peak_strength)
    {
      s->stroke_state = 3;
      if (now - s->last_hit_tick >= MS_TO_TICKS(HIT_LOCKOUT_MS))
      {
        // Jerk = accel rise / rise time (m/s^3), at least one sample of rise time
        float t_rise = (float)(s->peak_tick - s->brake_tick) / (float)osKernelGetTickFreq();
        if (t_rise < HIT_SAMPLE_DT)
        {
          t_rise = HIT_SAMPLE_DT;
        }
        float jerk = (s->peak_g - s->brake_g) * 9.81f / t_rise;

        // Impact speed from this stroke's peak swing rate (deg/s -> rad/s), on the axis
        // synthesis reads as tip speed, so speed = distance * peak rate
        vec3_t w_impact = { 0.0f, 0.0f, s->peak_rate / RAD2DEG };
        vec3_t j_impact = { 0.0f, 0.0f, jerk };
        sythesis_generator(drum, &w_impact, &j_impact, s);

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

/* HOSTTEST:BEGIN diag */
#if DIAG_STATS
// Format the cumulative STAT line (TESTING.md section 5, exact keys and order).
// Returns what snprintf returns (the untruncated length).
static int diag_stat_line(char *out, size_t size, uint32_t t_ms)
{
  return snprintf(out, size,
                  "STAT stm t_ms=%lu rx_bytes=%lu good=%lu crc=%lu icrc=%lu type=%lu id=%lu qdrop=%lu "
                  "L_rx=%lu R_rx=%lu L_gap=%lu L_miss=%lu R_gap=%lu R_miss=%lu rst=%lu "
                  "hits_L=%lu hits_R=%lu hap_sent=%lu hap_drop=%lu "
                  "play_kick=%lu play_snare=%lu play_hat=%lu play_tom=%lu play_crash=%lu "
                  "play_double=%lu\r\n",
                  (unsigned long)t_ms, (unsigned long)rx_bytes, (unsigned long)rx_good,
                  (unsigned long)rx_crc_err, (unsigned long)rx_inner_crc_err,
                  (unsigned long)rx_bad_type, (unsigned long)rx_bad_id, (unsigned long)rx_q_drop,
                  (unsigned long)diag_rx[PROTO_STICK_LEFT], (unsigned long)diag_rx[PROTO_STICK_RIGHT],
                  (unsigned long)rx_seq_gap[PROTO_STICK_LEFT], (unsigned long)rx_seq_missing[PROTO_STICK_LEFT],
                  (unsigned long)rx_seq_gap[PROTO_STICK_RIGHT], (unsigned long)rx_seq_missing[PROTO_STICK_RIGHT],
                  (unsigned long)rx_restarts,
                  (unsigned long)diag_hits[PROTO_STICK_LEFT], (unsigned long)diag_hits[PROTO_STICK_RIGHT],
                  (unsigned long)haptic_tx_sent, (unsigned long)haptic_tx_drop,
                  (unsigned long)diag_play_kick, (unsigned long)diag_play_snare,
                  (unsigned long)diag_play_hat, (unsigned long)diag_play_tom,
                  (unsigned long)diag_play_crash, (unsigned long)diag_play_double);
}
#endif
/* HOSTTEST:END diag */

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
    // dbg("ERROR: USART2 DMA receive start failed\r\n");
    Error_Handler();
  }
  // dbg("ESPRead: USART2 DMA receive started\r\n");
#if DIAG_STATS
  uint32_t diag_wake = osKernelGetTickCount();
#endif
  /* Infinite loop */
  for (;;)
  {
    // Reception runs in the interrupt. The task just sleeps, checks RX is still
    // running, and formats the (cumulative) link counters once a second
    // (uncomment the HAL_UART_Transmit below to print them on LPUART1).
#if DIAG_STATS
    diag_wake += osKernelGetTickFreq();   // fixed 1 s period, however long the print took
    osDelayUntil(diag_wake);
#else
    osDelay(1000);
#endif

    // Safety net: if an error left RX stopped and the restart in HAL_UART_ErrorCallback
    // failed, start it again here (in circular mode RxState stays BUSY_RX while running).
    taskENTER_CRITICAL();
    if (huart2.RxState == HAL_UART_STATE_READY)
      rx_restart();
    taskEXIT_CRITICAL();

#if DIAG_STATS
    // One STAT line per second (TESTING.md section 5). Blocking but bounded: this is the
    // only LPUART1 user in this task; comp_trans' "hit" prints get HAL_BUSY while it runs.
    static char stat_line[DIAG_STAT_LINE_MAX];
    uint32_t t_ms = (uint32_t)((uint64_t)osKernelGetTickCount() * 1000U / osKernelGetTickFreq());
    int n = diag_stat_line(stat_line, sizeof(stat_line), t_ms);
    if (n > 0)
    {
      if (n >= (int)sizeof(stat_line))
        n = (int)sizeof(stat_line) - 1;
      (void)HAL_UART_Transmit(&hlpuart1, (uint8_t *)stat_line, (uint16_t)n, DIAG_STAT_TX_TIMEOUT_MS);
    }
#else
    char line[256];
    imu_msg_t m = rx_latest;
    int len = snprintf(line, sizeof(line),
                       "rx bytes=%lu good=%lu crc=%lu icrc=%lu type=%lu id=%lu qdrop=%lu "
                       "gap0=%lu/%lu gap1=%lu/%lu rst=%lu | tx sent=%lu drop=%lu | "
                       "id=%d a=(%d,%d,%d) g=(%d,%d,%d)\r\n",
                       (unsigned long)rx_bytes, (unsigned long)rx_good, (unsigned long)rx_crc_err,
                       (unsigned long)rx_inner_crc_err, (unsigned long)rx_bad_type,
                       (unsigned long)rx_bad_id, (unsigned long)rx_q_drop,
                       (unsigned long)rx_seq_gap[0], (unsigned long)rx_seq_missing[0],
                       (unsigned long)rx_seq_gap[1], (unsigned long)rx_seq_missing[1],
                       (unsigned long)rx_restarts,
                       (unsigned long)haptic_tx_sent, (unsigned long)haptic_tx_drop,
                       m.id, m.ax, m.ay, m.az, m.gx, m.gy, m.gz);
    (void)len;
    // HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);
#endif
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

  // Drum samples: the arrays are raw bytes, read them as 16-bit samples
  // (the _len values are in bytes, 2 bytes per sample)
  drum_kick.data  = (const int16_t *)new_kick;
  drum_kick.len   = new_kick_len / 2;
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


  // We have to caluclate the difference between min and max of our bias
  // By checking it we avoid having a huge drift which can impact which zones we are hitting

  // Calculating sum in order to find average of our values
  int32_t ouput_counter = 0;
  vec3_t a_prev;
  bool have_prev;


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
          // dbg("[stick %d] gyro bias OK: (%d, %d, %d) spread=(%ld, %ld, %ld)\r\n", msg.id,
          //     (int)s->update.g_x, (int)s->update.g_y, (int)s->update.g_z, diff_gx, diff_gy, diff_gz);
        }
        else
        {
          s->sum_gx = 0;
          s->sum_gy = 0;
          s->sum_gz = 0;
          s->bias_times = 100;
          // dbg("[stick %d] bias retry (keep still): spread = (%ld, %ld, %ld), need <= 50\r\n",
          //     msg.id, diff_gx, diff_gy, diff_gz);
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
        // dbg("[stick %d] CAL button pressed%s\r\n", msg.id,
        //     s->bias_comp ? ", re-zeroing" : " (ignored: gyro bias not done yet)");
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
        s->stroke_state = 0; // a stroke open during CAL can't fire afterward
        // each drum stick will need to calibrate independently of each other
        // ideally both are in the same position so similar values when calibrating
        s->calib = false;
        // dbg("[stick %d] CAL done: roll=%d pitch=%d restMag=%d ready=%d\r\n", msg.id,
        //     (int)s->att.roll, (int)s->att.pitch, (int)s->att.restMag, s->att.ready);
        // CAL feedback off for now
        // if (s->att.ready)
        // {
        //   haptic_send((uint8_t)msg.id, 200);
        // }
      }

      // Screen: this stick is still calibrating (bias collecting/retrying, or CAL averaging)
      if (s->bias_times > 0 || s->bias || s->calib)
      {
        calib_tick[msg.id] = osKernelGetTickCount();
        calib_seen[msg.id] = 1;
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

        drum_t *drum_to_play = NULL;

        // Heading difference: live yaw (gyro bias already removed every sample in updateAttitude)
        // minus the yaw stored at CAL, wrapped to +-180 deg.
        float diff_yaw = s->att.yaw - s->update.yaw;
        if (diff_yaw >  180.0f) diff_yaw -= 360.0f;
        if (diff_yaw < -180.0f) diff_yaw += 360.0f;

        // Slow pull to center: move the stored center a little toward the live heading each
        s->update.yaw += (dt / YAW_RECENTER_TAU_S) * diff_yaw;
        if (s->update.yaw >  180.0f) s->update.yaw -= 360.0f;
        if (s->update.yaw < -180.0f) s->update.yaw += 360.0f;
        diff_yaw -= (dt / YAW_RECENTER_TAU_S) * diff_yaw;


        // Inner zone = within +-25 deg of the CAL heading
        bool inner = (abs(diff_yaw * 10.0f) < 250);

        float left_deg = YAW_POSITIVE_IS_LEFT ? diff_yaw : -diff_yaw;
        bool is_left_stick = (s->update.id == LEFT_STICK_ID);
        float inward_deg = is_left_stick ? -left_deg : left_deg; // >0 = turned toward the other stick

        if (fabsf(diff_yaw) < ZONE_CENTER_DEG) {
          drum_to_play = is_left_stick ? &drum_closed_hat : &drum_mid_tom;
        } else if (inward_deg >= ZONE_KICK_DEG) {
          drum_to_play = &drum_kick;
        } else {
          drum_to_play = is_left_stick ? &drum_snare : &drum_crash;
        }

// #if DEBUG_ATTITUDE
//         static uint16_t att_print_count[2];
//         if (++att_print_count[msg.id] >= DEBUG_ATT_EVERY)
//         {
//           att_print_count[msg.id] = 0;
//           // printed as integer tenths of a degree (no float printf needed)
//           dbg("[stick %d] roll=%d pitch=%d yaw=%d diff_yaw=%d (x0.1 deg) zone=%s stroke=%u\r\n",
//               msg.id, (int)(s->att.roll * 10.0f), (int)(s->att.pitch * 10.0f),
//               (int)(s->att.yaw * 10.0f), (int)(diff_yaw * 10.0f),
//               drum_to_play->drum_id, s->stroke_state);
//         }
// #endif

        // Hit detection + synthesis (inside hit_detect), after the drum for this zone is picked
        uint8_t hit = hit_detect(s, &msg, drum_to_play);
        if (hit > 0)
        {
#if DIAG_STATS
          diag_hits[(uint8_t)msg.id]++;
#endif
          // Third state: both sticks hit the inner zone at the same time -> kick at max
          s->last_hit_inner = inner;
          stick_state *other = &sticks[1 - msg.id];
          if (inner && other->last_hit_inner &&
              (s->last_hit_tick - other->last_hit_tick) <= MS_TO_TICKS(BOTH_HIT_WINDOW_MS))
          {
            play(&drum_kick, 1.0f, 1.0f, 1.0f);   // jerk, strike angle, speed all at max
#if DIAG_STATS
            diag_play_double++;
#endif
            other->last_hit_inner = false;        // one kick per pair of hits
            s->last_hit_inner = false;
            // dbg("[both] double inner hit -> kick at max\r\n");
          }

          haptic_send((uint8_t)msg.id, hit);   // non-blocking, PROTOCOL.md v2 HAPTIC frame
          char line[48];
          int len = snprintf(line, sizeof(line), "hit id=%d k=%u peak_rate=%d\r\n", msg.id, hit, (int)s->peak_rate);
          HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, len, 100);
        }
      }
    }
  }
  /* USER CODE END comp_trans */
}

/* USER CODE BEGIN Header_screen_task */
/**
* @brief Function implementing the screen thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_screen_task */
void screen_task(void *argument)
{
  /* USER CODE BEGIN screen_task */
  // Lowest-priority task: blocking I2C here never delays audio or hit detection.
  static const char *kind_name[] = { "none", "OLED", "16x2 LCD" };
  screen_logic_t logic = {0};
  screen_kind_t kind = SCREEN_NONE;
  screen_view_t last_view = VIEW_KEEP_PLAYING;
  int last_pct = -1;
  int reported = -1;   // last display result printed on LPUART1
  uint32_t next_probe = 0;
  uint32_t wake = osKernelGetTickCount();

  for (;;)
  {
    wake += MS_TO_TICKS(SCREEN_PERIOD_MS);
    uint32_t now = osKernelGetTickCount();
    uint32_t now_ms = now * 1000U / osKernelGetTickFreq();

    // Look for the display at start-up, and again every 2 s while there isn't one
    if (kind == SCREEN_NONE && (int32_t)(now - next_probe) >= 0)
    {
      kind = screen_init(&hi2c1);
      next_probe = now + MS_TO_TICKS(2000U);
      last_pct = -1;   // force a full redraw
      if ((int)kind != reported)   // print only when the result changes
      {
        reported = (int)kind;
        char line[80] = "[screen] display: ";   // no snprintf: this task has a 1 KB stack
        strcat(line, kind_name[kind]);
        if (kind == SCREEN_NONE)
        {
          // Show whatever does answer on I2C1, in case the display uses an unexpected address
          static const char hex[] = "0123456789ABCDEF";
          uint8_t found[8];
          int n = screen_scan(&hi2c1, found, 8);
          strcat(line, n ? " (I2C1 answers at:" : " (nothing on I2C1 PB8/PB9");
          for (int i = 0; i < n; i++)
          {
            char a[6] = " 0x00";
            a[3] = hex[found[i] >> 4];
            a[4] = hex[found[i] & 0xF];
            strcat(line, a);
          }
          strcat(line, ")");
        }
        strcat(line, "\r\n");
        HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, (uint16_t)strlen(line), 20);
      }
    }

    // Calibrating = either stick spent a sample calibrating in the last 300 ms
    bool cal = false;
    for (int i = 0; i < 2; i++)
      if (calib_seen[i] && (now - calib_tick[i]) < MS_TO_TICKS(SCREEN_CAL_TIMEOUT_MS))
        cal = true;

    int pct;
    screen_view_t view = screen_pick(&logic, now_ms, cal, ADC_buf[0], &pct);

    // Only talk to the display when what it shows changes
    if (kind != SCREEN_NONE && (view != last_view || last_pct < 0 ||
                                (view == VIEW_VOLUME && pct != last_pct)))
    {
      if (screen_draw(view, pct))
      {
        last_view = view;
        last_pct = pct;
      }
      else
      {
        kind = SCREEN_NONE;   // unplugged or glitched: probe again
      }
    }

    // A slow draw (a full OLED frame is ~100 ms at 100 kHz I2C) restarts the period
    // instead of running back-to-back passes to catch up
    uint32_t t = osKernelGetTickCount();
    if ((int32_t)(wake - t) <= 0)
      wake = t + 1U;
    osDelayUntil(wake);
  }
  /* USER CODE END screen_task */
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
