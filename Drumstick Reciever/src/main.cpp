// This is the DevkitV1 Receiver Chip

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>

// 7-bit I2C address (0x41). The Arduino Wire library takes the raw 7 bits;
// the R/W bit is added by hardware on the wire.
//   On the bus:  [1 0 0 0 0 0 1][R/W]
//                 ^-- 7-bit addr  ^-- 0 = write (0x82), 1 = read (0x83)
#define ESP_SLAVE_ADDR 0b1000001

// Must match the sender structure (28 bytes: 1 char + 3 padding + 6 floats)
typedef struct struct_message
{
  char id = 0;
  float ax, ay, az;
  float gx, gy, gz;
} struct_message;

// Create a struct_message called myData
struct_message myData;

// Called by the Wi-Fi task whenever an ESP-NOW packet arrives.
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  // Drop packets of the wrong size (no prints, to keep this callback fast)
  if (len != sizeof(myData)) return;

  memcpy(&myData, incomingData, sizeof(myData));
  Serial.printf("Accelerometer: ax=%.2f, ay=%.2f, az=%.2f.  Gyro: gx=%.2f, gy=%.2f, gz=%.2f\n", myData.ax, myData.ay, myData.az, myData.gx, myData.gy, myData.gz);

  // Preload the I2C TX buffer. The classic ESP32 can't clock-stretch as a
  // slave, so data must be ready BEFORE the STM32 issues a read.
  Wire.slaveWrite((uint8_t *)&myData, sizeof(myData));
}

// Receive info sent from the STM32 (currently just discarded).
void I2C_Receive(int numBytes) {
  while (Wire.available()) {
    Wire.read();
  }
}

// On request, refill the TX buffer so the *next* read also has data.
void I2C_Send() {
  Wire.slaveWrite((uint8_t *)&myData, sizeof(myData));
}


void setup() {
  // Initialize Serial Monitor
  Serial.begin(115200);

  // Set device as a Wi-Fi Station
  WiFi.mode(WIFI_STA);

  // I2C Event Handlers (register before begin)
  Wire.onReceive(I2C_Receive);
  Wire.onRequest(I2C_Send);

  // I2C Slave Set Up
  if (!Wire.begin((uint8_t)ESP_SLAVE_ADDR)) {
    Serial.println("Error initializing I2C slave");
  }

  // Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  // Once ESPNow is successfully Init, we will register for recv CB to get recv packer info
  esp_now_register_recv_cb(OnDataRecv);
}

void loop() {
  // put your main code here, to run repeatedly:
  delay(100);
}
