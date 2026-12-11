// This is the C3 Sender Chip
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_DRV2605.h>

// variables
//Jimmys uart broadcast {0xB0, 0x3F, 0xD3, 0x51, 0xEC, 0xAC}
uint8_t BROADCAST[] = {0xB0, 0x3F, 0xD3, 0x51, 0xEC, 0xAC};
//left is 0
//Left Stick is 0 and Right Stick is 1
const int STICK_ID = 0;
const int BUTTON_PIN = 4;
// Structure example to send data
// Must match the receiver structure
typedef struct struct_message
{
  char id;
  uint8_t calib_int;
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
} struct_message;

// Hit frame from the hub: AA FF id strength checksum
typedef struct hit_cmd
{
  uint8_t header0;
  uint8_t header1;
  uint8_t id;
  uint8_t strength;
  uint8_t checksum;
} hit_cmd;

// Create a struct_message called myData
struct_message myData;
esp_now_peer_info_t peerInfo;
Adafruit_MPU6050 mpu = Adafruit_MPU6050();
Adafruit_DRV2605 drv;

// set when a hit arrives, cleared in loop
volatile bool hit_flag = false;
volatile uint8_t hit_strength = 0;
bool buzzing = false;
uint32_t buzz_start = 0;

// DEBUG: counters printed once a second from loop()
volatile uint32_t dbg_ok = 0;      // send callback: hub acked
volatile uint32_t dbg_fail = 0;    // send callback: no ack from hub
volatile uint32_t dbg_rx_hit = 0;  // hit frames for this stick
volatile uint32_t dbg_rx_other = 0; // frames from the hub for the other stick / bad checksum
uint32_t dbg_sent = 0;             // esp_now_send returned OK
uint32_t dbg_send_err = 0;         // esp_now_send returned an error
uint32_t dbg_last_print = 0;

// funcitons
void OnDataSent(const esp_now_send_info_t *info, esp_now_send_status_t status)
{
  // DEBUG: count instead of printing every packet (100/s floods the port)
  if(status == ESP_NOW_SEND_FAIL) {
    dbg_fail++;
  } else {
    dbg_ok++;
  }
}

void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len)
{
  if(len != sizeof(hit_cmd)) {
    return;
  }
  hit_cmd cmd;
  memcpy(&cmd, incomingData, sizeof(cmd));
  // check checksum and that this hit is for this stick
  if(cmd.checksum == (uint8_t)(cmd.id + cmd.strength) && cmd.id == STICK_ID) {
    hit_strength = cmd.strength;
    hit_flag = true;
    dbg_rx_hit++;
  } else {
    dbg_rx_other++;
  }
}

// DEBUG: MPU6050 power register (0x6B); 0x40 = asleep (its power-on value), 0x01 = awake after begin()
static int dbg_mpu_reg(uint8_t reg) {
  Wire.beginTransmission(0x68); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(0x68, 1) != 1) return -2;
  return Wire.read();
}
static int dbg_mpu_pwr() { return dbg_mpu_reg(0x6B); }

void setup(){
  Serial.begin(115200);
  delay(2000);

  Wire.begin(SDA, SCL); // XIAO C3: SDA = D4, SCL = D5
  //Button Pin is D2
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  myData.id = STICK_ID;
  Serial.printf("\n[stick] DEBUG build, STICK_ID=%d, button pin GPIO%d\n", STICK_ID, BUTTON_PIN);
  if(!mpu.begin())
  {
    while(true){
      Serial.println("Could not find a valid LSM303 sensor, check wiring!");
      delay(1000);
    }
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
  mpu.setGyroRange(MPU6050_RANGE_2000_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);
  Serial.printf("[stick] MPU6050 OK, pwr_mgmt_1=0x%02X after begin\n", dbg_mpu_pwr());
  // DEBUG: config registers just written above (expect 0x1A=0x02 94 Hz, 0x1B=0x18 2000 dps, 0x1C=0x18 16 g)
  Serial.printf("[stick] MPU config 0x1A=0x%02X 0x1B=0x%02X 0x1C=0x%02X 0x19=0x%02X\n",
                dbg_mpu_reg(0x1A), dbg_mpu_reg(0x1B), dbg_mpu_reg(0x1C), dbg_mpu_reg(0x19));
  // DEBUG TEST ONLY: write wake (0x01) and 16 g (0x18) directly, then read back. Tells whether writes reach the chip.
  Wire.beginTransmission(0x68); Wire.write(0x6B); Wire.write(0x01); uint8_t we1 = Wire.endTransmission();
  Wire.beginTransmission(0x68); Wire.write(0x1C); Wire.write(0x18); uint8_t we2 = Wire.endTransmission();
  delay(10);
  Serial.printf("[stick] direct write test: i2c err=%d/%d, readback pwr_mgmt_1=0x%02X (want 0x01) 0x1C=0x%02X (want 0x18)\n",
                we1, we2, dbg_mpu_reg(0x6B), dbg_mpu_reg(0x1C));
  delay(100);
  Serial.printf("[stick] 100 ms later: pwr_mgmt_1=0x%02X 0x1C=0x%02X accel_x_h=0x%02X\n",
                dbg_mpu_reg(0x6B), dbg_mpu_reg(0x1C), dbg_mpu_reg(0x3B));

  // Haptic driver at 0x5A, same I2C bus as the IMU
  if(!drv.begin(&Wire)) {
    Serial.println("Could not find DRV2605L");
  } else {
    Serial.println("[stick] DRV2605L OK");
  }
  Serial.printf("[stick] pwr_mgmt_1=0x%02X after DRV setup\n", dbg_mpu_pwr());
  // Unsigned RTP in ERM open loop: 0x00 = full reverse, 0x80 = off, 0xFF = full forward
  drv.writeRegister8(DRV2605_REG_CONTROL3, drv.readRegister8(DRV2605_REG_CONTROL3) | 0x08);
  drv.setRealtimeValue(0x80); // load "off" before entering real-time mode
  drv.setMode(DRV2605_MODE_REALTIME);

  WiFi.mode(WIFI_STA);
  Serial.printf("[stick] my MAC %s, wifi channel %d\n", WiFi.macAddress().c_str(), (int)WiFi.channel());
  Serial.printf("[stick] pwr_mgmt_1=0x%02X after WiFi on\n", dbg_mpu_pwr());
  Serial.printf("[stick] sending to hub %02X:%02X:%02X:%02X:%02X:%02X\n",
                BROADCAST[0], BROADCAST[1], BROADCAST[2], BROADCAST[3], BROADCAST[4], BROADCAST[5]);
  
  // Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  // Once ESPNow is successfully Init, get the status of trasnmitted packet
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);

  // Register peer
  memcpy(peerInfo.peer_addr, BROADCAST, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  // Add peer
  if (esp_now_add_peer(&peerInfo) != ESP_OK){
    Serial.println("Failed to add peer");
    return;
  }
  Serial.println("[stick] ESP-NOW ready, stats print once a second");
  Serial.printf("[stick] pwr_mgmt_1=0x%02X after ESP-NOW\n", dbg_mpu_pwr());
}


void loop()
{
  // Start the buzz when a hit arrives
  if(hit_flag) {
    hit_flag = false;
    Serial.printf("hit k=%d\n", hit_strength);
    // map strength 0-255 onto 0x80 (off) to 0xFF (full forward)
    drv.setRealtimeValue(0x80 + (hit_strength >> 1));
    buzzing = true;
    buzz_start = millis();
  }
  // Stop the buzz after 50 ms
  if(buzzing && millis() - buzz_start >= 50) {
    drv.setRealtimeValue(0x80); // 0x80 = no drive
    buzzing = false;
  }

  // Set values to send
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  const float A = 2048.0f / SENSORS_GRAVITY_STANDARD; // 16G range, 16-bit signed integer
  myData.ax = lroundf(a.acceleration.x * A);
  myData.ay = lroundf(a.acceleration.y * A);
  myData.az = lroundf(a.acceleration.z * A);

  const float G = 16.4f / SENSORS_DPS_TO_RADS; // 2000 deg/s range, 16-bit signed integer
  myData.gx = lroundf(g.gyro.x * G);
  myData.gy = lroundf(g.gyro.y * G);
  myData.gz = lroundf(g.gyro.z * G);

  myData.calib_int = (1 - digitalRead(BUTTON_PIN));

  // Send message via ESP-NOW
  esp_err_t result = esp_now_send(BROADCAST, (uint8_t *)&myData, sizeof(myData));

  // DEBUG: count instead of printing every packet
  if (result != ESP_OK) {
    dbg_send_err++;
  } else {
    dbg_sent++;
  }

  // DEBUG: once a second, what this stick sent and one sample of what it measured
  if (millis() - dbg_last_print >= 1000) {
    dbg_last_print = millis();
    float axg = myData.ax / 2048.0f, ayg = myData.ay / 2048.0f, azg = myData.az / 2048.0f;
    Serial.printf("[stick %d] sent=%lu ok=%lu fail=%lu err=%lu | hits rx=%lu other=%lu | "
                  "a(g)=%.2f %.2f %.2f |a|=%.2f  g(dps)=%.0f %.0f %.0f  raw a=%d %d %d g=%d %d %d | cal=%d\n",
                  STICK_ID, dbg_sent, dbg_ok, dbg_fail, dbg_send_err, dbg_rx_hit, dbg_rx_other,
                  axg, ayg, azg, sqrtf(axg * axg + ayg * ayg + azg * azg),
                  myData.gx / 16.4f, myData.gy / 16.4f, myData.gz / 16.4f,
                  myData.ax, myData.ay, myData.az, myData.gx, myData.gy, myData.gz, myData.calib_int);
    dbg_sent = 0; dbg_ok = 0; dbg_fail = 0; dbg_send_err = 0;

    // DEBUG: read the MPU6050 straight over I2C (0x68): who-am-i, power register, raw accel X
    uint8_t who = 0xEE, pwr = 0xEE, axh = 0xEE, axl = 0xEE;
    Wire.beginTransmission(0x68); Wire.write(0x75); uint8_t e1 = Wire.endTransmission(false);
    if (Wire.requestFrom(0x68, 1) == 1) who = Wire.read();
    Wire.beginTransmission(0x68); Wire.write(0x6B); uint8_t e2 = Wire.endTransmission(false);
    if (Wire.requestFrom(0x68, 1) == 1) pwr = Wire.read();
    Wire.beginTransmission(0x68); Wire.write(0x3B); uint8_t e3 = Wire.endTransmission(false);
    if (Wire.requestFrom(0x68, 2) == 2) { axh = Wire.read(); axl = Wire.read(); }
    Serial.printf("[stick %d] MPU regs: i2c err=%d/%d/%d who_am_i=0x%02X pwr_mgmt_1=0x%02X accel_x=0x%02X%02X\n",
                  STICK_ID, e1, e2, e3, who, pwr, axh, axl);
  }
  delay(10);
}
