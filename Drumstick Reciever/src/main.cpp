// This is the DevkitV1 Receiver Chip

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>

// Must match the sender structure
typedef struct struct_message
{
  char id = 0;
  uint8_t calib_int;
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
} struct_message;

// Create a struct_message called myData
struct_message myData;
// Hit frames go to both sticks, each stick keeps only its own id
uint8_t BROADCAST[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
esp_now_peer_info_t peerInfo;

void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  if(len != sizeof(myData)) {
    Serial.println("Received data size mismatch");
    return;
  }
  // memcpy(&myData, incomingData, sizeof(myData));
  // Serial.printf("Accelerometer: ax=%.2f, ay=%.2f, az=%.2f.  Gyro: gx=%.2f, gy=%.2f, gz=%.2f\n", myData.ax, myData.ay, myData.az, myData.gx, myData.gy, myData.gz);
  uint8_t header[2] = {0xAA, 0xFF}; // Start bytes
  uint8_t sum = 0;
  for(int i = 0; i < len; i++) sum += incomingData[i];
  Serial2.write(header, 2); // Send start bytes to Serial2
  Serial2.write(incomingData, len); // Send the received data to Serial2
  Serial2.write(sum); // Send the checksum of the data to Serial2
}

void setup() {
  // Initialize Serial Monitor
  Serial.begin(115200); // RX, TX pins for Testing
  Serial2.begin(460800, SERIAL_8N1, 4, 5); // RX, TX pins for Serial2
  
  // Set device as a Wi-Fi Station
  WiFi.mode(WIFI_STA);

  // Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  // Once ESPNow is successfully Init, we will register for recv CB to get recv packer info
  esp_now_register_recv_cb(OnDataRecv);

  // Register broadcast peer
  memcpy(peerInfo.peer_addr, BROADCAST, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add peer");
  }
}

void loop() {
  // Forward each 5 byte hit frame from the Nucleo: AA FF id strength checksum
  while (Serial2.available() >= 5) {
    if (Serial2.peek() != 0xAA) {
      Serial2.read(); // not the start of a frame, skip it
    }
    else {
      uint8_t frame[5];
      Serial2.readBytes(frame, 5);
      esp_now_send(BROADCAST, frame, 5);
      Serial.printf("hit id=%d k=%d\n", frame[2], frame[3]);
    }
  }
  delay(1);
}
