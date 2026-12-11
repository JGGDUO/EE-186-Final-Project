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

// DEBUG: per-stick counters, filled in the receive callback, printed once a second from loop()
volatile uint32_t dbg_pkts[2] = {0, 0};      // packets this second per stick id
volatile uint32_t dbg_bad_id = 0;            // right size, id not 0 or 1
volatile uint32_t dbg_bad_len = 0;           // wrong size
volatile int dbg_last_bad_len = 0;
volatile bool dbg_seen[2] = {false, false};
uint8_t dbg_mac[2][6];                       // sender MAC for each id
struct_message dbg_last[2];                  // last packet for each id
volatile uint32_t dbg_hits_fwd = 0;          // hit frames relayed to the sticks
volatile uint32_t dbg_hit_send_err = 0;      // esp_now_send errors on the relay
uint32_t dbg_last_print = 0;

void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  if(len != sizeof(myData)) {
    // DEBUG: count instead of printing from the Wi-Fi callback
    dbg_bad_len++;
    dbg_last_bad_len = len;
    return;
  }
  // DEBUG: remember who sent what (does not change what goes to the Nucleo)
  uint8_t id = incomingData[0];
  if(id <= 1) {
    dbg_pkts[id]++;
    dbg_seen[id] = true;
    memcpy(dbg_mac[id], info->src_addr, 6);
    memcpy(&dbg_last[id], incomingData, sizeof(struct_message));
  } else {
    dbg_bad_id++;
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
  // DEBUG: this must match the BROADCAST address in both sticks' Sender code
  delay(500);
  Serial.printf("\n[hub] DEBUG build, my MAC %s, wifi channel %d, Serial2 460800 RX=GPIO4 TX=GPIO5\n",
                WiFi.macAddress().c_str(), (int)WiFi.channel());

  // Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  // Once ESPNow is successfully Init, we will register for recv CB to get recv packer info
  esp_now_register_recv_cb(OnDataRecv);
  Serial.println("[hub] ESP-NOW ready, stats print once a second");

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
      esp_err_t r = esp_now_send(BROADCAST, frame, 5);
      dbg_hits_fwd++;
      if (r != ESP_OK) dbg_hit_send_err++;
      Serial.printf("[hub] hit from Nucleo -> sticks: id=%d k=%d sum=%s%s\n", frame[2], frame[3],
                    frame[4] == (uint8_t)(frame[2] + frame[3]) ? "ok" : "BAD",
                    r == ESP_OK ? "" : " (send error)");
    }
  }
  // DEBUG: once a second, packets per stick, who sent them, and one sample from each
  if (millis() - dbg_last_print >= 1000) {
    dbg_last_print = millis();
    for (int i = 0; i < 2; i++) {
      if (!dbg_seen[i]) {
        Serial.printf("[hub] stick %d: nothing received yet\n", i);
        continue;
      }
      struct_message m = dbg_last[i];
      Serial.printf("[hub] stick %d: %lu pkt/s from %02X:%02X:%02X:%02X:%02X:%02X | a(g)=%.2f %.2f %.2f g(dps)=%.0f %.0f %.0f cal=%d\n",
                    i, dbg_pkts[i],
                    dbg_mac[i][0], dbg_mac[i][1], dbg_mac[i][2], dbg_mac[i][3], dbg_mac[i][4], dbg_mac[i][5],
                    m.ax / 2048.0f, m.ay / 2048.0f, m.az / 2048.0f,
                    m.gx / 16.4f, m.gy / 16.4f, m.gz / 16.4f, m.calib_int);
      dbg_pkts[i] = 0;
    }
    Serial.printf("[hub] bad size=%lu (last len %d) bad id=%lu | hits relayed=%lu send errors=%lu\n",
                  dbg_bad_len, dbg_last_bad_len, dbg_bad_id, dbg_hits_fwd, dbg_hit_send_err);
  }
  delay(1);
}
