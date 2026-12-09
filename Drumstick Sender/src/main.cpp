// This is the C3 Sender Chip
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Adafruit_MPU6050.h>

// variables
uint8_t BROADCAST[] = {0xB0, 0x3F, 0xD3, 0x51, 0xEC, 0xAC};

// Sample/send period. FreeRTOS tick is 1 ms, so use a whole number of ms.
const uint32_t SAMPLE_PERIOD_MS = 2; // 2 ms -> 500 Hz

// struct __attribute__((packed)) Payload {
//   uint8_t id;
//   uint32_t sequence;

// };

// Structure example to send data
// Must match the receiver structure
typedef struct struct_message
{
  char id = 0;
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
} struct_message; // 14 bytes (1 pad after id)

// Create a struct_message called myData
struct_message myData;
esp_now_peer_info_t peerInfo;
Adafruit_MPU6050 mpu = Adafruit_MPU6050();

// funcitons
void OnDataSent(const esp_now_send_info_t *info, esp_now_send_status_t status)
{
  if(status == ESP_NOW_SEND_FAIL) {
    Serial.println("Delivery Fail");
  }
}

void setup(){
  Serial.begin(115200);
  delay(2000);

  Wire.begin(SDA, SCL); // XIAO C3: SDA = D4, SCL = D5
  Wire.setClock(400000); // 400 kHz fast-mode I2C: IMU read ~0.4 ms instead of ~1.6 ms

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

  WiFi.mode(WIFI_STA);
  
  // Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  // Once ESPNow is successfully Init, get the status of trasnmitted packet
  esp_now_register_send_cb(OnDataSent);

  // Register peer
  memcpy(peerInfo.peer_addr, BROADCAST, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  // Add peer
  if (esp_now_add_peer(&peerInfo) != ESP_OK){
    Serial.println("Failed to add peer");
    return;
  }
}


void loop()
{
  // Fixed-rate timing: wake every SAMPLE_PERIOD_MS measured from the last wake,
  // so the read/send time doesn't add to the period (unlike delay()).
  static TickType_t lastWake = xTaskGetTickCount();
  vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));

  // Read the IMU
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Build the packet
  const float A = 2048.0f / SENSORS_GRAVITY_STANDARD; // 16G range, 16-bit signed integer
  const float G = 16.4f / SENSORS_DPS_TO_RADS;        // 2000 deg/s range, 16-bit signed integer
  myData.ax = lroundf(a.acceleration.x * A);
  myData.ay = lroundf(a.acceleration.y * A);
  myData.az = lroundf(a.acceleration.z * A);
  myData.gx = lroundf(g.gyro.x * G);
  myData.gy = lroundf(g.gyro.y * G);
  myData.gz = lroundf(g.gyro.z * G);

  // Send message via ESP-NOW
  esp_err_t result = esp_now_send(BROADCAST, (uint8_t *)&myData, sizeof(myData));

  if (result != ESP_OK) {
    Serial.println("Error sending the data");
  }
}