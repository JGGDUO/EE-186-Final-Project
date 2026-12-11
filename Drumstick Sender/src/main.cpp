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
    Serial.println("Delivery Fail");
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

  // Haptic driver at 0x5A, same I2C bus as the IMU
  if(!drv.begin(&Wire)) {
    Serial.println("Could not find DRV2605L");
  }
  // 0 to 255 means off to full
  drv.writeRegister8(DRV2605_REG_CONTROL3, drv.readRegister8(DRV2605_REG_CONTROL3) | 0x08);
  drv.setMode(DRV2605_MODE_REALTIME);

  WiFi.mode(WIFI_STA);
  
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
    Serial.println("Error sending the data");
  }
  delay(10);
}
