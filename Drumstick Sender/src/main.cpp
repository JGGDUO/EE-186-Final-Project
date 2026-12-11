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
const int STICK_ID = 1;
const int BUTTON_PIN = 4;

// Debug prints over USB serial (115200)
#define DEBUG_PRINT 1        // 0 = turn off all the extra debug prints
#define DEBUG_IMU_EVERY 50   // print IMU values every N loops (~0.5 s)
#define DEBUG_STATS_MS 1000  // print send/recv stats this often

// debug counters (callbacks only count, loop() prints)
volatile uint32_t dbg_send_ok = 0, dbg_send_fail = 0, dbg_send_err = 0;
volatile uint32_t dbg_recv_total = 0, dbg_recv_bad_len = 0, dbg_recv_bad_sum = 0, dbg_recv_other_id = 0;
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

// funcitons
void OnDataSent(const esp_now_send_info_t *info, esp_now_send_status_t status)
{
  if(status == ESP_NOW_SEND_FAIL) {
    dbg_send_fail++;
  } else {
    dbg_send_ok++;
  }
}

void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len)
{
  dbg_recv_total++;
  if(len != sizeof(hit_cmd)) {
    dbg_recv_bad_len++;
    return;
  }
  hit_cmd cmd;
  memcpy(&cmd, incomingData, sizeof(cmd));
  // check checksum and that this hit is for this stick
  if(cmd.checksum != (uint8_t)(cmd.id + cmd.strength)) {
    dbg_recv_bad_sum++;
  } else if(cmd.id != STICK_ID) {
    dbg_recv_other_id++;
  } else {
    hit_strength = cmd.strength;
    hit_flag = true;
  }
}

void setup(){
  Serial.begin(115200);
  delay(2000);
  Serial.printf("\n=== Drumstick sender boot, STICK_ID=%d (%s) ===\n", STICK_ID, STICK_ID == 0 ? "left" : "right");

  Wire.begin(SDA, SCL); // XIAO C3: SDA = D4, SCL = D5
  Serial.printf("I2C started SDA=%d SCL=%d\n", SDA, SCL);
  //Button Pin is D2
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  myData.id = STICK_ID;
  if(!mpu.begin())
  {
    while(true){
      Serial.println("Could not find a valid MPU6050 sensor, check wiring!");
      delay(1000);
    }
  }
  Serial.println("MPU6050 found");
  mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
  mpu.setGyroRange(MPU6050_RANGE_2000_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);

  // Haptic driver at 0x5A, same I2C bus as the IMU
  if(!drv.begin(&Wire)) {
    Serial.println("Could not find DRV2605L");
  } else {
    Serial.println("DRV2605L found");
  }
  // 0 to 255 means off to full
  drv.writeRegister8(DRV2605_REG_CONTROL3, drv.readRegister8(DRV2605_REG_CONTROL3) | 0x08);
  drv.setMode(DRV2605_MODE_REALTIME);

  WiFi.mode(WIFI_STA);
  Serial.printf("My MAC: %s  WiFi channel: %d\n", WiFi.macAddress().c_str(), WiFi.channel());
  Serial.printf("Peer MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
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
  Serial.printf("ESP-NOW ready, sending %d-byte packets\n", (int)sizeof(myData));
}


void loop()
{
  // Start the buzz when a hit arrives
  if(hit_flag) {
    hit_flag = false;
    Serial.printf("hit k=%d\n", hit_strength);
    drv.setRealtimeValue(hit_strength);
    buzzing = true;
    buzz_start = millis();
  }
  // Stop the buzz after 50 ms
  if(buzzing && millis() - buzz_start >= 50) {
    drv.setRealtimeValue(0);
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

  if (result != ESP_OK) {
    dbg_send_err++;
#if DEBUG_PRINT
    Serial.printf("Error sending the data: %s\n", esp_err_to_name(result));
#endif
  }

#if DEBUG_PRINT
  // Button edges
  static uint8_t prev_btn = 0;
  if (myData.calib_int != prev_btn) {
    Serial.printf("button %s\n", myData.calib_int ? "PRESSED (CAL)" : "released");
    prev_btn = myData.calib_int;
  }

  // Raw IMU values (the same counts the STM32 receives)
  static uint32_t loop_count = 0;
  if (++loop_count >= DEBUG_IMU_EVERY) {
    loop_count = 0;
    Serial.printf("imu a=(%d,%d,%d) g=(%d,%d,%d) btn=%u\n",
                  myData.ax, myData.ay, myData.az, myData.gx, myData.gy, myData.gz, myData.calib_int);
  }

  // Link stats once a second
  static uint32_t last_stats = 0;
  if (millis() - last_stats >= DEBUG_STATS_MS) {
    last_stats = millis();
    Serial.printf("[stats] sent ok=%lu fail=%lu err=%lu | recv=%lu bad_len=%lu bad_sum=%lu other_id=%lu\n",
                  dbg_send_ok, dbg_send_fail, dbg_send_err,
                  dbg_recv_total, dbg_recv_bad_len, dbg_recv_bad_sum, dbg_recv_other_id);
    dbg_send_ok = dbg_send_fail = dbg_send_err = 0;
    dbg_recv_total = dbg_recv_bad_len = dbg_recv_bad_sum = dbg_recv_other_id = 0;
  }
#endif
  delay(10);
}
