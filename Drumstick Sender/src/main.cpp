// This is the C3 Sender Chip
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Adafruit_MPU6050.h>

// variables
//Jimmys uart broadcast {0xB0, 0x3F, 0xD3, 0x51, 0xEC, 0xAC}
uint8_t BROADCAST[] = {0xB4, 0xBF, 0xE9, 0x6B, 0x15, 0x70};
//left is 0
const int STICK_ID = 0;
// struct __attribute__((packed)) Payload {
//   uint8_t id;
//   uint32_t sequence;

// };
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
  //Button Pin is D2
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  myData.id = STICK_ID;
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
    Serial.println("Error sending the data");
  }
  delay(10);
}