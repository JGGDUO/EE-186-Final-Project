// This is the C3 Sender Chip
// Moves data only: sends the raw MPU6500 registers to the hub every 10 ms and
// writes the drive byte the STM32 chose to the DRV2605L. Wire format: PROTOCOL.md (v2).
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <FastIMU.h>
#include <Adafruit_DRV2605.h>

// variables
// Hub (ESP32 DevKit V1) MAC; the hub prints its MAC at boot, check that it matches
uint8_t HUB_MAC[] = {0xB0, 0x3F, 0xD3, 0x51, 0xEC, 0xAC};
const uint8_t WIFI_CHANNEL = 1;
// Left stick is 0, right stick is 1. Set by the build, not here: in platformio.ini
// env:left_stick builds 0 and env:right_stick builds 1 (pio run -e right_stick -t upload).
#ifndef STICK_ID
#error "STICK_ID not set: build the left_stick or right_stick environment"
#endif
#if STICK_ID != 0 && STICK_ID != 1
#error "STICK_ID must be 0 (left) or 1 (right)"
#endif
// Pipeline test build (TESTING.md section 3): env:left_stick_test / env:right_stick_test.
// Every test feature is inside #if TEST_MODE; the normal builds are unchanged.
#ifndef TEST_MODE
#define TEST_MODE 0
#endif
const int BUTTON_PIN = 4;
const uint32_t SEND_PERIOD_US = 10000; // one IMU packet every 10 ms
const uint8_t MPU_ADDR = 0x68;
const uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B; // 14 bytes: accel XYZ, temp, gyro XYZ (big-endian)

// Must match PROTOCOL.md v2
#define PROTO_STICK_LEFT   0
#define PROTO_STICK_RIGHT  1
#define PROTO_BTN_CAL      0x01
#define PROTO_RTP_OFF      0x80   // DRV2605L unsigned open-loop RTP: 0x80 = no drive

// Must match PROTOCOL.md v2
// Uplink IMU packet: stick -> hub
typedef struct __attribute__((packed)) {
  uint8_t stick_id;          // 0 = left, 1 = right
  uint8_t seq;               // +1 per packet from this stick, wraps 255 -> 0
  uint8_t buttons;           // bit0 = CAL button held (1 = pressed)
  int16_t ax, ay, az;        // raw MPU6500 ACCEL_*OUT registers (0x3B..), +-16 g (2048 LSB/g)
  int16_t gx, gy, gz;        // raw MPU6500 GYRO_*OUT registers (0x43..), +-2000 dps (16.4 LSB/dps)
  uint8_t crc;               // crc8 of bytes 0..14
} imu_pkt_t;
static_assert(sizeof(imu_pkt_t) == 16, "imu_pkt_t must be 16 bytes (PROTOCOL.md v2)");

// Must match PROTOCOL.md v2
// Downlink haptic packet: STM32 -> hub -> stick
typedef struct __attribute__((packed)) {
  uint8_t stick_id;          // which stick should buzz
  uint8_t drive;             // DRV2605L RTP byte, chosen by the STM32 (0x80 = off,
                             // 0xFF = full forward; never below 0x80)
  uint8_t duration_ms;       // buzz length; the stick writes PROTO_RTP_OFF after this
  uint8_t seq;               // +1 per haptic packet from the STM32, wraps
  uint8_t crc;               // crc8 of bytes 0..3
} haptic_pkt_t;
static_assert(sizeof(haptic_pkt_t) == 5, "haptic_pkt_t must be 5 bytes (PROTOCOL.md v2)");

imu_pkt_t pkt;
uint8_t tx_seq = 0;
esp_now_peer_info_t peerInfo;
// FastIMU driver for the MPU6500 (WHO_AM_I 0x70) on the sticks' MPU-9250/6500 boards.
// Only the 3-axis accelerometer and 3-axis gyro are used.
MPU6500 imu;
const char *imu_chip = "none";   // "MPU6500" once init succeeded
const uint8_t MPU_REG_SMPLRT_DIV = 0x19;
const uint8_t MPU_REG_CONFIG = 0x1A;
const uint8_t MPU_REG_GYRO_CONFIG = 0x1B;
const uint8_t MPU_REG_ACCEL_CONFIG = 0x1C;
const uint8_t MPU_REG_ACCEL_CONFIG2 = 0x1D; // accel DLPF
const uint8_t MPU_REG_WHO_AM_I = 0x75;
const uint8_t WHO_AM_I_MPU6500 = 0x70;
calData imu_cal = {0}; // valid = false: no on-stick bias correction, the STM32 calibrates (gyro bias + CAL button)
Adafruit_DRV2605 drv;

// Haptic request from the receive callback (Wi-Fi task) to loop().
// One word: bit 31 = pending, bits 8..15 = duration ms, bits 0..7 = drive.
// Written and taken under haptic_mux so loop never sees half of an update.
portMUX_TYPE haptic_mux = portMUX_INITIALIZER_UNLOCKED;
uint32_t haptic_req = 0;
const uint32_t HAPTIC_PENDING = 0x80000000u;

bool buzzing = false;
uint32_t buzz_start = 0;
uint32_t buzz_ms = 0;
uint32_t next_send_us = 0;

// DEBUG: counters printed once a second from loop()
volatile uint32_t dbg_ok = 0;       // send callback: hub acked
volatile uint32_t dbg_fail = 0;     // send callback: no ack from hub
volatile uint32_t dbg_rx_hit = 0;   // haptic packets for this stick
volatile uint32_t dbg_rx_other = 0; // wrong length, other stick, or drive < 0x80
volatile uint32_t dbg_rx_bad = 0;   // bad CRC
uint32_t dbg_i2c_err = 0;           // MPU6500 burst read failed, sample not sent
uint32_t dbg_sent = 0;              // esp_now_send returned OK
uint32_t dbg_send_err = 0;          // esp_now_send returned an error
uint32_t dbg_last_print = 0;

#if TEST_MODE
// Test commands are ordinary haptic packets with drive = 0x80 (TESTING.md section 2)
const uint8_t TEST_ECHO_DURATION = 0;       // ECHO: seq = seq of the IMU packet echoed
const uint8_t TEST_BURST_DURATION = 0xFF;   // BURST_START
const uint32_t BURST_N = 200;               // packets per burst
const uint32_t BURST_PERIOD_US = 2000;      // 500 Hz during a burst
const uint32_t TEST_RTT_MAX_US = 500000;    // older echoes are ignored
const int TEST_IMU_TRIES = 3;               // then continue with synthetic samples
const uint32_t TEST_BOOT_REPRINT_MS = 3000; // USB CDC may connect after the first boot line

// Filled in setup(), printed in the boot line
bool test_imu_ok = false;
bool test_drv_ok = false;
bool test_peer_ok = false;
char test_i2c_list[96] = "none";
uint32_t test_boot_print_ms = 0;
bool test_boot_reprinted = false;

// Shared with the Wi-Fi task (OnDataRecv); all read and written under test_mux
portMUX_TYPE test_mux = portMUX_INITIALIZER_UNLOCKED;
uint32_t test_send_us[256] = {0}; // micros() when each seq was sent, 0 = unknown
uint32_t test_echo_rx = 0;
uint32_t test_rtt_n = 0;
uint32_t test_rtt_min = 0;
uint32_t test_rtt_max = 0;
uint64_t test_rtt_sum = 0;
uint32_t test_hit_rx = 0;
bool test_burst_req = false;

// loop() only
uint32_t test_burst_left = 0; // packets left in the current burst, 0 = idle
uint32_t test_bursts = 0;
uint32_t test_synth_n = 0;    // synthetic sample counter
#endif

// functions
// CRC-8/SMBUS: poly 0x07, init 0x00, no reflection, no final XOR. Call with c = 0.
static uint8_t crc8(const uint8_t *p, size_t n, uint8_t c)
{
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++)
      c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

// Big-endian register pair (high byte first) to int16
static int16_t be16(const uint8_t *b)
{
  return (int16_t)(((uint16_t)b[0] << 8) | b[1]);
}

// One 14-byte burst read from ACCEL_XOUT_H: ax ay az, temp (skipped), gx gy gz.
// Returns false if the I2C transfer fails. Kept instead of FastIMU's imu.update(): that one
// can't report an I2C error (a loose wire would send stale/garbage samples the STM32 could
// read as a hit), and it converts to float g/dps when the protocol wants raw counts.
static bool read_mpu_raw(imu_pkt_t *p)
{
  uint8_t b[14];
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  p->ax = be16(&b[0]);
  p->ay = be16(&b[2]);
  p->az = be16(&b[4]);
  // b[6..7] = temperature, not sent
  p->gx = be16(&b[8]);
  p->gy = be16(&b[10]);
  p->gz = be16(&b[12]);
  return true;
}

// One IMU register read directly; -1 if the chip does not answer
static int read_mpu_reg(uint8_t reg)
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

// FastIMU init of the MPU6500: checks WHO_AM_I == 0x70, resets and wakes the chip.
// Returns 0 on success. *who = WHO_AM_I read directly for messages (-1 = no answer).
static int imu_init(int *who)
{
  imu_chip = "none";
  *who = read_mpu_reg(MPU_REG_WHO_AM_I);
  int err = imu.init(imu_cal, MPU_ADDR);
  if (err == 0) imu_chip = "MPU6500";
  return err;
}

// WHO_AM_I for messages: "0x70", or "none" if the chip did not answer
static String who_str(int who)
{
  if (who < 0) return String("none");
  char b[8];
  snprintf(b, sizeof(b), "0x%02X", who & 0xFF);
  return String(b);
}

// The exact config the STM32 is tuned for: +-16 g (2048 LSB/g), +-2000 dps (16.4 LSB/dps),
// 1 kHz sample rate (SMPLRT_DIV 0), gyro DLPF_CFG 2 (92 Hz, FCHOICE_B = 00) and accel
// A_DLPF_CFG 2 in ACCEL_CONFIG2 (92 Hz). Reads the registers back, prints them in one line,
// returns true if all match.
static bool imu_configure()
{
  bool ok = imu.setAccelRange(16) == 0 && imu.setGyroRange(2000) == 0 &&
            imu.setGyroODR(1000) == 1000 && imu.setGyroLPF(98) == 98 &&
            imu.setAccelLPF(92) == 92;

  int smplrt = read_mpu_reg(MPU_REG_SMPLRT_DIV);
  int config = read_mpu_reg(MPU_REG_CONFIG);
  int gyro = read_mpu_reg(MPU_REG_GYRO_CONFIG);
  int accel = read_mpu_reg(MPU_REG_ACCEL_CONFIG);
  int accel2 = read_mpu_reg(MPU_REG_ACCEL_CONFIG2);
  ok = ok && smplrt == 0x00 && config >= 0 && (config & 0x07) == 0x02 &&
       gyro >= 0 && (gyro & 0x1B) == 0x18 && accel >= 0 && (accel & 0x18) == 0x18 &&
       accel2 >= 0 && (accel2 & 0x0F) == 0x02;

  Serial.printf("[stick] IMU MPU6500 regs SMPLRT_DIV=0x%02X CONFIG=0x%02X GYRO_CONFIG=0x%02X ACCEL_CONFIG=0x%02X ACCEL_CONFIG2=0x%02X %s\n",
                smplrt & 0xFF, config & 0xFF, gyro & 0xFF, accel & 0xFF, accel2 & 0xFF,
                ok ? "(config ok)" : "(CONFIG MISMATCH)");
  return ok;
}

#if TEST_MODE
// Synthetic sample when the IMU is missing, so the radio path can still be tested.
// Deterministic: a slow 6 degree tilt circle, one turn per 400 samples (4 s at 100 Hz),
// |a| = 2048 counts (1 g) so it never looks like a hit; small matching gyro (~2 dps).
static void synth_sample(imu_pkt_t *p, uint32_t n)
{
  const float two_pi = 6.2831853f;
  float ph = (float)(n % 400u) * (two_pi / 400.0f);
  float s = sinf(ph), c = cosf(ph);
  float ax = 200.0f * s, ay = 200.0f * c;
  p->ax = (int16_t)lroundf(ax);
  p->ay = (int16_t)lroundf(ay);
  p->az = (int16_t)lroundf(sqrtf(2048.0f * 2048.0f - ax * ax - ay * ay));
  p->gx = (int16_t)lroundf(30.0f * c);
  p->gy = (int16_t)lroundf(-30.0f * s);
  p->gz = 0;
}

// Addresses that ACK on the I2C bus, e.g. "0x5A,0x68", or "none"
static void test_i2c_scan()
{
  size_t n = 0;
  test_i2c_list[0] = '\0';
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0 && n + 6 < sizeof(test_i2c_list)) {
      n += snprintf(test_i2c_list + n, sizeof(test_i2c_list) - n, "%s0x%02X", n ? "," : "", a);
    }
  }
  if (n == 0) strcpy(test_i2c_list, "none");
}

static void test_print_boot()
{
  Serial.printf("TEST BOOT role=%s id=%d mac=%s hub=%02X:%02X:%02X:%02X:%02X:%02X ch=%d peer=%s imu=%s imu_chip=%s drv=%s i2c=%s\n",
                STICK_ID == 0 ? "LEFT" : "RIGHT", STICK_ID, WiFi.macAddress().c_str(),
                HUB_MAC[0], HUB_MAC[1], HUB_MAC[2], HUB_MAC[3], HUB_MAC[4], HUB_MAC[5],
                (int)WiFi.channel(), test_peer_ok ? "ok" : "fail",
                test_imu_ok ? "ok" : "missing", imu_chip, test_drv_ok ? "ok" : "missing", test_i2c_list);
  test_boot_print_ms = millis();
}

// Counters since boot or the last 'r'
static void test_reset_counters()
{
  dbg_sent = 0; dbg_ok = 0; dbg_fail = 0; dbg_send_err = 0; dbg_i2c_err = 0;
  dbg_rx_hit = 0; dbg_rx_other = 0; dbg_rx_bad = 0;
  test_bursts = 0;
  portENTER_CRITICAL(&test_mux);
  test_echo_rx = 0;
  test_rtt_n = 0; test_rtt_min = 0; test_rtt_max = 0; test_rtt_sum = 0;
  test_hit_rx = 0;
  portEXIT_CRITICAL(&test_mux);
}

// Local haptic test: queue a buzz exactly like a haptic packet from the STM32 would
// (same haptic_req hand-off, so loop() drives the motor through the normal path).
static void test_queue_buzz(uint8_t drive, uint8_t ms)
{
  portENTER_CRITICAL(&haptic_mux);
  haptic_req = HAPTIC_PENDING | ((uint32_t)ms << 8) | drive;
  portEXIT_CRITICAL(&haptic_mux);
}

// DRV2605L registers: STATUS (device id in bits 7:5, OVER_TEMP bit 1, OC_DETECT bit 0),
// MODE (5 = real-time playback), RTP (current drive byte), FEEDBACK (bit 7 = 0 for ERM),
// CONTROL3 (bit 3 = unsigned RTP, bit 5 = ERM open loop)
static void test_print_drv()
{
  uint8_t st = drv.readRegister8(DRV2605_REG_STATUS);
  uint8_t mode = drv.readRegister8(DRV2605_REG_MODE);
  uint8_t rtp = drv.readRegister8(DRV2605_REG_RTPIN);
  uint8_t fb = drv.readRegister8(DRV2605_REG_FEEDBACK);
  uint8_t c3 = drv.readRegister8(DRV2605_REG_CONTROL3);
  uint8_t lib = drv.readRegister8(DRV2605_REG_LIBRARY);
  uint8_t ratedv = drv.readRegister8(DRV2605_REG_RATEDV);
  uint8_t clampv = drv.readRegister8(DRV2605_REG_CLAMPV);
  uint8_t vbat = drv.readRegister8(DRV2605_REG_VBAT);
  Serial.printf("DRV status=0x%02X (id=%u over_temp=%u overcurrent=%u) mode=0x%02X rtp=0x%02X feedback=0x%02X (%s) control3=0x%02X (unsigned_rtp=%u erm_open_loop=%u)\n",
                st, st >> 5, (st >> 1) & 1, st & 1, mode, rtp, fb, (fb & 0x80) ? "LRA" : "ERM",
                c3, (c3 >> 3) & 1, (c3 >> 5) & 1);
  // VBAT: VDD seen by the driver = VBAT * 5.6 V / 255. ERM open loop: full-scale drive
  // (RTP 0xFF) = OD_CLAMP * 21.59 mV, limited by VDD.
  Serial.printf("DRV supply VDD=%.2f V  OD_CLAMP=0x%02X -> full-scale %.2f V  RATED_V=0x%02X  library=%u\n",
                vbat * 5.6f / 255.0f, clampv, clampv * 0.02159f, ratedv, lib & 0x07);
}

// Back to real-time playback with the motor off (load 0x80 before entering RTP mode)
static void test_back_to_rtp()
{
  drv.setRealtimeValue(PROTO_RTP_OFF);
  drv.setMode(DRV2605_MODE_REALTIME);
}

// Wait for the driver's GO bit to clear (effect or diagnostic finished); false on timeout
static bool test_wait_go(uint32_t timeout_ms)
{
  uint32_t t0 = millis();
  while (drv.readRegister8(DRV2605_REG_GO) & 0x01) {
    if (millis() - t0 > timeout_ms) return false;
    delay(5);
  }
  return true;
}

// The driver's own "Buzz 1 - 100%" effect (ERM library A, effect 47) three times,
// played by the chip itself: rules our RTP path in or out.
static void test_play_effect()
{
  buzzing = false;
  drv.setMode(DRV2605_MODE_INTTRIG);
  drv.selectLibrary(1);
  drv.setWaveform(0, 47);
  drv.setWaveform(1, 47);
  drv.setWaveform(2, 47);
  drv.setWaveform(3, 0);
  drv.go();
  bool done = test_wait_go(3000);
  test_back_to_rtp();
  Serial.printf("DRV effect 47 x3 %s\n", done ? "played" : "TIMEOUT");
}

// The driver's actuator diagnostic: checks the motor for an open or short circuit.
// Runs with ERM_OPEN_LOOP cleared, then restores CONTROL3 and RTP mode.
static void test_run_diag()
{
  buzzing = false;
  uint8_t c3 = drv.readRegister8(DRV2605_REG_CONTROL3);
  drv.writeRegister8(DRV2605_REG_CONTROL3, c3 & ~0x20);
  drv.setMode(DRV2605_MODE_DIAGNOS);
  drv.go();
  bool done = test_wait_go(3000);
  uint8_t st = drv.readRegister8(DRV2605_REG_STATUS);
  drv.writeRegister8(DRV2605_REG_CONTROL3, c3);
  test_back_to_rtp();
  if (!done) Serial.println("DRV diagnostic TIMEOUT");
  else Serial.printf("DRV diagnostic %s (status=0x%02X, DIAG_RESULT=%u, over_temp=%u, overcurrent=%u)\n",
                     (st & 0x08) ? "FAIL: motor open or shorted" : "PASS: motor connected",
                     st, (st >> 3) & 1, (st >> 1) & 1, st & 1);
}

// USB serial commands: 'b' = burst, 'r' = reset counters, haptic test: '1' light (0xA0),
// '2' medium (0xC0), '3' full (0xFF) for 250 ms each, 'h' = a real hit buzz (0xF2, 147 ms,
// what the STM32 sends for k = 200), 'f' = full drive for 1 s, 'e' = the driver's own
// buzz effect, 'x' = motor open/short diagnostic, 'd' = print DRV2605L registers.
// Then the send schedule: 10 ms, or BURST_PERIOD_US for BURST_N packets during a burst.
static void test_send_tick()
{
  bool burst = false;
  while (Serial.available() > 0) {
    int ch = Serial.read();
    if (ch == 'b') burst = true;
    else if (ch == 'r') test_reset_counters();
    else if (ch == '1') test_queue_buzz(0xA0, 250);
    else if (ch == '2') test_queue_buzz(0xC0, 250);
    else if (ch == '3') test_queue_buzz(0xFF, 250);
    else if (ch == 'h') test_queue_buzz(0xF2, 147);
    else if (ch == 'd') test_print_drv();
    else if (ch == 'f') {
      drv.setRealtimeValue(0xFF);
      buzzing = true; buzz_start = millis(); buzz_ms = 1000;
      Serial.println("haptic drive=0xFF 1000 ms (test)");
    }
    else if (ch == 'e') test_play_effect();
    else if (ch == 'x') test_run_diag();
  }
  portENTER_CRITICAL(&test_mux);
  if (test_burst_req) burst = true;
  test_burst_req = false;
  portEXIT_CRITICAL(&test_mux);

  uint32_t now = micros();
  if (burst && test_burst_left == 0) { // a request during a burst is ignored
    test_burst_left = BURST_N;
    test_bursts++;
    next_send_us = now; // first burst packet now
  }

  if ((int32_t)(now - next_send_us) < 0) return;

  bool have = true;
  if (test_imu_ok) {
    have = read_mpu_raw(&pkt); // on an I2C error skip this send, as in the normal build
    if (!have) dbg_i2c_err++;
  } else {
    synth_sample(&pkt, test_synth_n++);
  }
  if (have) {
    pkt.stick_id = STICK_ID;
    pkt.seq = tx_seq;
    pkt.buttons = (digitalRead(BUTTON_PIN) == LOW) ? PROTO_BTN_CAL : 0;
    pkt.crc = crc8((const uint8_t *)&pkt, sizeof(pkt) - 1, 0);

    uint32_t t = micros();
    portENTER_CRITICAL(&test_mux);
    test_send_us[tx_seq] = t ? t : 1; // 0 means unknown
    portEXIT_CRITICAL(&test_mux);
    esp_err_t result = esp_now_send(HUB_MAC, (const uint8_t *)&pkt, sizeof(pkt));
    if (result != ESP_OK) {
      dbg_send_err++;
      portENTER_CRITICAL(&test_mux);
      test_send_us[tx_seq] = 0;
      portEXIT_CRITICAL(&test_mux);
    } else {
      dbg_sent++;
    }
    tx_seq++; // +1 per packet, wraps 255 -> 0
  }

  if (test_burst_left > 0) test_burst_left--;
  uint32_t period = (test_burst_left > 0) ? BURST_PERIOD_US : SEND_PERIOD_US;
  next_send_us += period;
  // more than a whole period behind: resync instead of sending a burst of catch-up packets
  if ((int32_t)(now - next_send_us) >= 0) next_send_us = now + period;
}

// Once a second, cumulative (TESTING.md section 3)
static void test_print_stat()
{
  uint32_t echo_rx, rtt_n, rtt_min, rtt_max, hit_rx;
  uint64_t rtt_sum;
  portENTER_CRITICAL(&test_mux);
  echo_rx = test_echo_rx; rtt_n = test_rtt_n; rtt_min = test_rtt_min; rtt_max = test_rtt_max;
  rtt_sum = test_rtt_sum; hit_rx = test_hit_rx;
  portEXIT_CRITICAL(&test_mux);
  uint32_t rtt_avg = rtt_n ? (uint32_t)(rtt_sum / rtt_n) : 0;
  Serial.printf("STAT stick=%c t_ms=%lu sent=%lu send_ok=%lu send_fail=%lu send_err=%lu echo_rx=%lu "
                "rtt_us_min=%lu rtt_us_avg=%lu rtt_us_max=%lu hit_rx=%lu bursts=%lu burst=%s imu=%s i2c_err=%lu\n",
                STICK_ID == 0 ? 'L' : 'R', (unsigned long)millis(), (unsigned long)dbg_sent,
                (unsigned long)dbg_ok, (unsigned long)dbg_fail, (unsigned long)dbg_send_err,
                (unsigned long)echo_rx, (unsigned long)rtt_min, (unsigned long)rtt_avg,
                (unsigned long)rtt_max, (unsigned long)hit_rx, (unsigned long)test_bursts,
                test_burst_left ? "active" : "idle", test_imu_ok ? "ok" : "synthetic",
                (unsigned long)dbg_i2c_err);
}
#endif

void OnDataSent(const esp_now_send_info_t *info, esp_now_send_status_t status)
{
  // DEBUG: count instead of printing every packet (100/s floods the port)
  if(status == ESP_NOW_SEND_FAIL) {
    dbg_fail = dbg_fail + 1;
  } else {
    dbg_ok = dbg_ok + 1;
  }
}

// Runs in the Wi-Fi task: check the packet and hand the request to loop(). No I2C here.
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len)
{
  if(len != (int)sizeof(haptic_pkt_t)) {
    dbg_rx_other = dbg_rx_other + 1;
    return;
  }
  haptic_pkt_t cmd;
  memcpy(&cmd, incomingData, sizeof(cmd));
  if(crc8((const uint8_t *)&cmd, 4, 0) != cmd.crc) {
    dbg_rx_bad = dbg_rx_bad + 1;
    return;
  }
  // below 0x80 would run the motor in reverse
  if(cmd.stick_id != STICK_ID || cmd.drive < PROTO_RTP_OFF) {
    dbg_rx_other = dbg_rx_other + 1;
    return;
  }
#if TEST_MODE
  // Test commands (drive = 0x80): never written to the motor, so a buzz in progress keeps going
  if(cmd.drive == PROTO_RTP_OFF && cmd.duration_ms == TEST_ECHO_DURATION) {
    uint32_t now = micros();
    portENTER_CRITICAL(&test_mux);
    test_echo_rx++;
    uint32_t t = test_send_us[cmd.seq];
    if(t != 0) {
      uint32_t rtt = now - t;
      if(rtt <= TEST_RTT_MAX_US) {
        if(test_rtt_n == 0 || rtt < test_rtt_min) test_rtt_min = rtt;
        if(rtt > test_rtt_max) test_rtt_max = rtt;
        test_rtt_sum += rtt;
        test_rtt_n++;
      }
      test_send_us[cmd.seq] = 0; // one rtt per send
    }
    portEXIT_CRITICAL(&test_mux);
    return;
  }
  if(cmd.drive == PROTO_RTP_OFF && cmd.duration_ms == TEST_BURST_DURATION) {
    portENTER_CRITICAL(&test_mux);
    test_burst_req = true;
    portEXIT_CRITICAL(&test_mux);
    return;
  }
#endif

  portENTER_CRITICAL(&haptic_mux);
  haptic_req = HAPTIC_PENDING | ((uint32_t)cmd.duration_ms << 8) | cmd.drive;
  portEXIT_CRITICAL(&haptic_mux);
  dbg_rx_hit = dbg_rx_hit + 1;
#if TEST_MODE
  if(cmd.drive > PROTO_RTP_OFF) {
    portENTER_CRITICAL(&test_mux);
    test_hit_rx++;
    portEXIT_CRITICAL(&test_mux);
  }
#endif
}

void setup(){
  Serial.begin(115200);
  delay(2000);
  Serial.printf("\n=== Drumstick sender boot, STICK_ID=%d (%s) ===\n", STICK_ID, STICK_ID == 0 ? "left" : "right");

  Wire.begin(SDA, SCL); // XIAO C3: SDA = D4, SCL = D5
  Serial.printf("I2C started SDA=%d SCL=%d\n", SDA, SCL);
#if TEST_MODE
  test_i2c_scan();
  Serial.printf("[stick] TEST: I2C bus scan: %s\n", test_i2c_list);
#endif
  //Button Pin is D2
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  Serial.printf("\n[stick] STICK_ID=%d, button pin GPIO%d\n", STICK_ID, BUTTON_PIN);
  // FastIMU checks WHO_AM_I (0x70), resets and wakes the MPU6500, then imu_configure()
  // sets the exact config the STM32 is tuned for and reads it back.
  int imu_err = -1, imu_who = -1;
#if TEST_MODE
  // Test build: a few tries, then carry on with synthetic samples instead of blocking
  for (int i = 0; i < TEST_IMU_TRIES && !test_imu_ok; i++) {
    imu_err = imu_init(&imu_who);
    if (imu_err == 0) {
      test_imu_ok = true;
    } else {
      Serial.printf("Could not find the MPU6500 (WHO_AM_I=%s, want 0x70 MPU6500, "
                    "init error %d), try %d of %d\n", who_str(imu_who).c_str(), imu_err, i + 1, TEST_IMU_TRIES);
      delay(200);
    }
  }
  if (test_imu_ok) {
#else
  while ((imu_err = imu_init(&imu_who)) != 0) {
    Serial.printf("Could not find the MPU6500 (WHO_AM_I=%s, want 0x70 MPU6500, "
                  "init error %d), check wiring!\n", who_str(imu_who).c_str(), imu_err);
    delay(1000);
  }
#endif
  Serial.printf("%s found (WHO_AM_I=0x%02X)\n", imu_chip, imu_who & 0xFF);
  if (!imu_configure()) {
    Serial.println("[stick] WARNING: IMU config not applied as expected");
  }
  Serial.printf("[stick] %s OK\n", imu_chip);
#if TEST_MODE
  } else {
    Serial.println("[stick] TEST: IMU missing, sending synthetic samples (imu=synthetic)");
  }
#endif

  // Haptic driver at 0x5A, same I2C bus as the IMU
  if(!drv.begin(&Wire)) {
    Serial.println("Could not find DRV2605L");
  } else {
#if TEST_MODE
    test_drv_ok = true;
#endif
    Serial.println("[stick] DRV2605L OK");
  }
  // Unsigned RTP in ERM open loop: 0x00 = full reverse, 0x80 = off, 0xFF = full forward
  drv.writeRegister8(DRV2605_REG_CONTROL3, drv.readRegister8(DRV2605_REG_CONTROL3) | 0x08);
  drv.setRealtimeValue(PROTO_RTP_OFF); // load "off" before entering real-time mode
  drv.setMode(DRV2605_MODE_REALTIME);

  // ESP-NOW on Wi-Fi channel 1, STA mode, not connected to an AP
  WiFi.mode(WIFI_STA);
  if (esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    Serial.println("Error setting Wi-Fi channel");
  }
  Serial.printf("[stick] my MAC %s, wifi channel %d\n", WiFi.macAddress().c_str(), (int)WiFi.channel());
  Serial.printf("[stick] sending to hub %02X:%02X:%02X:%02X:%02X:%02X\n",
                HUB_MAC[0], HUB_MAC[1], HUB_MAC[2], HUB_MAC[3], HUB_MAC[4], HUB_MAC[5]);

  // Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
#if TEST_MODE
    test_print_boot(); // peer=fail
#endif
    return;
  }

  // Hub as a unicast peer so ESP-NOW retries at the MAC layer
  memcpy(peerInfo.peer_addr, HUB_MAC, 6);
  peerInfo.channel = WIFI_CHANNEL;
  peerInfo.ifidx = WIFI_IF_STA;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK){
    Serial.println("Failed to add peer");
#if TEST_MODE
    test_print_boot(); // peer=fail
#endif
    return;
  }
#if TEST_MODE
  test_peer_ok = true;
#endif

  // Send results are counted; received haptic packets go to loop()
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);

  next_send_us = micros();
  Serial.println("[stick] ESP-NOW ready, stats print once a second");
#if TEST_MODE
  test_print_boot();
#endif
}


void loop()
{
  // Take a haptic request from the receive callback, if any
  uint32_t req;
  portENTER_CRITICAL(&haptic_mux);
  req = haptic_req;
  haptic_req = 0;
  portEXIT_CRITICAL(&haptic_mux);

  // Start (or replace) the buzz; a new packet during a buzz restarts the timer
  if(req & HAPTIC_PENDING) {
    uint8_t drive = req & 0xFF; // already checked >= 0x80 in OnDataRecv
    buzz_ms = (req >> 8) & 0xFF;
    Serial.printf("haptic drive=0x%02X %lu ms\n", drive, (unsigned long)buzz_ms);
    drv.setRealtimeValue(drive);
    buzzing = true;
    buzz_start = millis();
  }
  // Stop the buzz when its time is up
  if(buzzing && millis() - buzz_start >= buzz_ms) {
    drv.setRealtimeValue(PROTO_RTP_OFF); // 0x80 = no drive
    buzzing = false;
  }

#if TEST_MODE
  // Same send path plus seq send times, bursts and synthetic samples (test_send_tick)
  test_send_tick();
  if (!test_boot_reprinted && millis() - test_boot_print_ms >= TEST_BOOT_REPRINT_MS) {
    test_boot_reprinted = true;
    test_print_boot();
  }
  if (millis() - dbg_last_print >= 1000) {
    dbg_last_print = millis();
    test_print_stat();
  }
#else
  // Fixed 10 ms send schedule
  uint32_t now = micros();
  if((int32_t)(now - next_send_us) >= 0) {
    next_send_us += SEND_PERIOD_US;
    // more than a whole period behind: resync instead of sending a burst
    if((int32_t)(now - next_send_us) >= 0) {
      next_send_us = now + SEND_PERIOD_US;
    }

    // Raw registers straight into the packet; on an I2C error skip this send
    if (!read_mpu_raw(&pkt)) {
      dbg_i2c_err++;
    } else {
      pkt.stick_id = STICK_ID;
      pkt.seq = tx_seq;
      pkt.buttons = (digitalRead(BUTTON_PIN) == LOW) ? PROTO_BTN_CAL : 0;
      pkt.crc = crc8((const uint8_t *)&pkt, sizeof(pkt) - 1, 0);

      // Send message via ESP-NOW (asynchronous; the result arrives in OnDataSent)
      esp_err_t result = esp_now_send(HUB_MAC, (const uint8_t *)&pkt, sizeof(pkt));
      tx_seq++; // +1 per packet, wraps 255 -> 0

      // DEBUG: count instead of printing every packet
      if (result != ESP_OK) {
        dbg_send_err++;
      } else {
        dbg_sent++;
      }
    }
  }

  // DEBUG: once a second, what this stick sent and one sample (g and dps for printing only)
  if (millis() - dbg_last_print >= 1000) {
    dbg_last_print = millis();
    float axg = pkt.ax / 2048.0f, ayg = pkt.ay / 2048.0f, azg = pkt.az / 2048.0f;
    Serial.printf("[stick %d] seq=%u sent=%lu ok=%lu fail=%lu err=%lu i2c_err=%lu | hits rx=%lu other=%lu badcrc=%lu | "
                  "a(g)=%.2f %.2f %.2f |a|=%.2f  g(dps)=%.0f %.0f %.0f  raw a=%d %d %d g=%d %d %d | cal=%d\n",
                  STICK_ID, (unsigned)pkt.seq, (unsigned long)dbg_sent, (unsigned long)dbg_ok,
                  (unsigned long)dbg_fail, (unsigned long)dbg_send_err, (unsigned long)dbg_i2c_err,
                  (unsigned long)dbg_rx_hit, (unsigned long)dbg_rx_other, (unsigned long)dbg_rx_bad,
                  axg, ayg, azg, sqrtf(axg * axg + ayg * ayg + azg * azg),
                  pkt.gx / 16.4f, pkt.gy / 16.4f, pkt.gz / 16.4f,
                  pkt.ax, pkt.ay, pkt.az, pkt.gx, pkt.gy, pkt.gz, pkt.buttons & PROTO_BTN_CAL);
    dbg_sent = 0; dbg_ok = 0; dbg_fail = 0; dbg_send_err = 0; dbg_i2c_err = 0;
  }
#endif

  delay(1); // let lower-priority tasks run; the 10 ms schedule above sets the send rate
}
