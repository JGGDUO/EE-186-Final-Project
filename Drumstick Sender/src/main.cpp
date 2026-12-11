// This is the C3 Sender Chip
// Moves data only: sends the raw MPU6050 registers to the hub every 10 ms and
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
  int16_t ax, ay, az;        // raw MPU6050 ACCEL_*OUT registers (0x3B..), +-16 g (2048 LSB/g)
  int16_t gx, gy, gz;        // raw MPU6050 GYRO_*OUT registers (0x43..), +-2000 dps (16.4 LSB/dps)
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
MPU6050 imu;        // FastIMU driver: init and configuration of the IMU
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
uint32_t dbg_i2c_err = 0;           // MPU6050 burst read failed, sample not sent
uint32_t dbg_sent = 0;              // esp_now_send returned OK
uint32_t dbg_send_err = 0;          // esp_now_send returned an error
uint32_t dbg_last_print = 0;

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

  portENTER_CRITICAL(&haptic_mux);
  haptic_req = HAPTIC_PENDING | ((uint32_t)cmd.duration_ms << 8) | cmd.drive;
  portEXIT_CRITICAL(&haptic_mux);
  dbg_rx_hit = dbg_rx_hit + 1;
}

void setup(){
  Serial.begin(115200);
  delay(2000);
  Serial.printf("\n=== Drumstick sender boot, STICK_ID=%d (%s) ===\n", STICK_ID, STICK_ID == 0 ? "left" : "right");

  Wire.begin(SDA, SCL); // XIAO C3: SDA = D4, SCL = D5
  Serial.printf("I2C started SDA=%d SCL=%d\n", SDA, SCL);
  //Button Pin is D2
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  Serial.printf("\n[stick] STICK_ID=%d, button pin GPIO%d\n", STICK_ID, BUTTON_PIN);
  // FastIMU: checks WHO_AM_I, resets the chip, then we set the exact config the STM32 is tuned for.
  // Same register settings as before (Adafruit lib): +-16 g, +-2000 dps, DLPF_CFG 2 (94/98 Hz), 1 kHz sample rate.
  int imu_err;
  while ((imu_err = imu.init(imu_cal, MPU_ADDR)) != 0) {
    Serial.printf("Could not find a valid MPU6050 sensor (FastIMU init error %d), check wiring!\n", imu_err);
    delay(1000);
  }
  Serial.println("MPU6050 found");
  if (imu.setAccelRange(16) != 0 || imu.setGyroRange(2000) != 0 ||
      imu.setGyroODR(1000) != 1000 || imu.setGyroLPF(98) != 98) {
    Serial.println("[stick] WARNING: MPU6050 config not applied as expected");
  }
  Serial.println("[stick] MPU6050 OK");

  // Haptic driver at 0x5A, same I2C bus as the IMU
  if(!drv.begin(&Wire)) {
    Serial.println("Could not find DRV2605L");
  } else {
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
    return;
  }

  // Hub as a unicast peer so ESP-NOW retries at the MAC layer
  memcpy(peerInfo.peer_addr, HUB_MAC, 6);
  peerInfo.channel = WIFI_CHANNEL;
  peerInfo.ifidx = WIFI_IF_STA;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK){
    Serial.println("Failed to add peer");
    return;
  }

  // Send results are counted; received haptic packets go to loop()
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);

  next_send_us = micros();
  Serial.println("[stick] ESP-NOW ready, stats print once a second");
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

  delay(1); // let lower-priority tasks run; the 10 ms schedule above sets the send rate
}
