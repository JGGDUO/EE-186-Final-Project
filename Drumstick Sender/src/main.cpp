// This is the C3 Sender Chip
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Adafruit_MPU6050.h>

// variables
uint8_t BROADCAST[] = {0x20, 0x50, 0x0D, 0x4E, 0xD3, 0x40}; // receiver MAC 20:50:0d:4e:d3:40
// struct __attribute__((packed)) Payload {
//   uint8_t id;
//   uint32_t sequence;

// };

// Structure example to send data
// Must match the receiver structure
typedef struct struct_message
{
  char id = 0;
  float ax, ay, az;
  float gx, gy, gz;
} struct_message;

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
  // Set values to send
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  myData.ax = a.acceleration.x;
  myData.ay = a.acceleration.y;
  myData.az = a.acceleration.z;

  myData.gx = g.gyro.x;
  myData.gy = g.gyro.y;
  myData.gz = g.gyro.z;

  // Send message via ESP-NOW
  esp_err_t result = esp_now_send(BROADCAST, (uint8_t *)&myData, sizeof(myData));

  if (result != ESP_OK) {
    Serial.println("Error sending the data");
  }
  delay(10);
}