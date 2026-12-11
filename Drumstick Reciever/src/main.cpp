// This is the DevkitV1 Receiver Chip (hub, "disk1")
// Bridge only: sticks -> ESP-NOW -> UART frames -> STM32, and STM32 haptic frames -> ESP-NOW -> one stick.
// No hit detection here, see PROTOCOL.md for every byte.

#include <Arduino.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFi.h>
#include <string.h>

#define WIFI_CHANNEL 1
#define UART_BAUD    460800
#define UART_RX_PIN  4      // <- STM32 PD5 (USART2_TX)
#define UART_TX_PIN  5      // -> STM32 PD6 (USART2_RX)
#define IMU_Q_DEPTH  32

// ==== protocol code (host test copies everything between these two lines) ====
// Must match PROTOCOL.md v2

#define PROTO_STICK_LEFT   0
#define PROTO_STICK_RIGHT  1
#define PROTO_BTN_CAL      0x01

#define PROTO_RTP_OFF      0x80   // DRV2605L unsigned open-loop RTP: 0x80 = no drive

typedef struct __attribute__((packed)) {
  uint8_t stick_id;          // 0 = left, 1 = right
  uint8_t seq;               // +1 per packet from this stick, wraps 255 -> 0
  uint8_t buttons;           // bit0 = CAL button held (1 = pressed)
  int16_t ax, ay, az;        // raw MPU6050 counts, +-16 g range (2048 LSB/g)
  int16_t gx, gy, gz;        // raw MPU6050 counts, +-2000 dps range (16.4 LSB/dps)
  uint8_t crc;               // crc8 of bytes 0..14
} imu_pkt_t;                 // sizeof == 16 (static_assert it)

typedef struct __attribute__((packed)) {
  uint8_t stick_id;          // which stick should buzz
  uint8_t drive;             // DRV2605L RTP byte, chosen by the STM32 (0x80 = off,
                             // 0xFF = full forward; never below 0x80)
  uint8_t duration_ms;       // buzz length; the stick writes PROTO_RTP_OFF after this
  uint8_t seq;               // +1 per haptic packet from the STM32, wraps
  uint8_t crc;               // crc8 of bytes 0..3
} haptic_pkt_t;              // sizeof == 5 (static_assert it)

static_assert(sizeof(imu_pkt_t) == 16, "imu_pkt_t must be 16 bytes (PROTOCOL.md v2)");
static_assert(sizeof(haptic_pkt_t) == 5, "haptic_pkt_t must be 5 bytes (PROTOCOL.md v2)");

// UART frame: AA 55 type len payload crc, crc over type+len+payload
#define FRAME_SOF0        0xAA
#define FRAME_SOF1        0x55
#define FRAME_TYPE_IMU    0x01
#define FRAME_TYPE_HAPTIC 0x02
#define IMU_FRAME_LEN     (4 + sizeof(imu_pkt_t) + 1)     // 21
#define HAPTIC_FRAME_LEN  (4 + sizeof(haptic_pkt_t) + 1)  // 10

static uint8_t crc8(const uint8_t *p, size_t n, uint8_t c)   /* call with c = 0 */
{
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++)
      c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

// Wrap one IMU packet in a 21 byte UART frame
static size_t build_imu_frame(const imu_pkt_t *p, uint8_t out[IMU_FRAME_LEN])
{
  out[0] = FRAME_SOF0;
  out[1] = FRAME_SOF1;
  out[2] = FRAME_TYPE_IMU;
  out[3] = sizeof(imu_pkt_t);
  memcpy(&out[4], p, sizeof(imu_pkt_t));
  out[IMU_FRAME_LEN - 1] = crc8(&out[2], IMU_FRAME_LEN - 3, 0);
  return IMU_FRAME_LEN;
}

// What feed() found after each byte
enum parse_result_t {
  PARSE_NONE = 0,     // nothing finished yet
  PARSE_OK,           // valid haptic packet in pkt
  PARSE_BAD_TYPE,     // type/len pair is not HAPTIC/5
  PARSE_BAD_CRC,      // frame crc failed
  PARSE_BAD_INNER,    // frame ok, haptic packet crc failed
  PARSE_BAD_ID,       // stick_id not 0 or 1
};

// Byte at a time parser for STM32 -> hub frames (PROTOCOL.md section 3)
struct haptic_parser_t {
  enum { S_SOF0, S_SOF1, S_TYPE, S_LEN, S_PAYLOAD, S_CRC } state = S_SOF0;
  uint8_t hdr[2 + sizeof(haptic_pkt_t)];  // type, len, payload (what the frame crc covers)
  uint8_t idx = 0;
  haptic_pkt_t pkt;                       // last valid packet

  parse_result_t feed(uint8_t b) {
    switch (state) {
    case S_SOF0:
      if (b == FRAME_SOF0) state = S_SOF1;
      return PARSE_NONE;
    case S_SOF1:
      if (b == FRAME_SOF1) state = S_TYPE;
      else if (b != FRAME_SOF0) state = S_SOF0;  // AA AA 55 still syncs
      return PARSE_NONE;
    case S_TYPE:
      hdr[0] = b;
      state = S_LEN;
      return PARSE_NONE;
    case S_LEN:
      hdr[1] = b;
      if (hdr[0] != FRAME_TYPE_HAPTIC || b != sizeof(haptic_pkt_t)) {
        state = S_SOF0;
        return PARSE_BAD_TYPE;
      }
      idx = 0;
      state = S_PAYLOAD;
      return PARSE_NONE;
    case S_PAYLOAD:
      hdr[2 + idx++] = b;
      if (idx == sizeof(haptic_pkt_t)) state = S_CRC;
      return PARSE_NONE;
    case S_CRC:
    default:
      state = S_SOF0;
      if (crc8(hdr, sizeof(hdr), 0) != b) return PARSE_BAD_CRC;
      if (crc8(&hdr[2], sizeof(haptic_pkt_t) - 1, 0) != hdr[2 + sizeof(haptic_pkt_t) - 1]) return PARSE_BAD_INNER;
      if (hdr[2] > PROTO_STICK_RIGHT) return PARSE_BAD_ID;
      memcpy(&pkt, &hdr[2], sizeof(haptic_pkt_t));
      return PARSE_OK;
    }
  }
};
// ==== end of protocol code ====

uint8_t BROADCAST[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static const char *HUB_MAC_STR = "B0:3F:D3:51:EC:AC";

// IMU packets from the Wi-Fi task to loop()
QueueHandle_t imu_q = NULL;

// Sender MAC per stick id, written by the callback, read by loop() under mac_mux
portMUX_TYPE mac_mux = portMUX_INITIALIZER_UNLOCKED;
uint8_t rx_mac[2][6];
bool rx_mac_learned[2] = {false, false};
bool rx_mac_changed[2] = {false, false};   // set by callback, cleared by loop()

// Peers as loop() has registered them (loop only)
uint8_t peer_mac[2][6];
bool peer_ok[2] = {false, false};          // unicast peer is registered, use it for haptics
bool peer_pending[2] = {false, false};     // new MAC still needs adding
uint32_t peer_retry_ms[2] = {0, 0};

// Counters written by the callback (only ever incremented there, 32 bit reads are atomic)
volatile uint32_t cnt_rx[2] = {0, 0};      // accepted packets per stick
volatile uint32_t cnt_gap[2] = {0, 0};     // missing seq numbers per stick
volatile uint32_t cnt_dup[2] = {0, 0};     // same seq twice in a row
volatile uint32_t cnt_bad_len = 0;
volatile int     cnt_last_bad_len = 0;
volatile uint32_t cnt_bad_crc = 0;
volatile uint32_t cnt_bad_id = 0;
volatile uint32_t cnt_q_full = 0;
uint8_t cb_last_seq[2];                    // callback only
bool cb_have_seq[2] = {false, false};      // callback only

// Counters written by loop()
uint32_t cnt_fwd = 0;                      // IMU frames written to Serial2
uint32_t cnt_hap_ok = 0;                   // haptic packets relayed
uint32_t cnt_hap_bad_crc = 0;              // frame or inner crc failed
uint32_t cnt_hap_bad_type = 0;             // unknown type/len
uint32_t cnt_hap_bad_id = 0;
uint32_t cnt_hap_send_err = 0;             // esp_now_send failed

// DEBUG: last packet per stick as loop() forwarded it, and last second's counts
imu_pkt_t dbg_last[2];
bool dbg_seen[2] = {false, false};
uint32_t dbg_prev_rx[2] = {0, 0};
uint32_t dbg_last_print = 0;

haptic_parser_t parser;

// Runs in the Wi-Fi task: check, queue, remember the MAC. No Serial, no peer changes here.
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != (int)sizeof(imu_pkt_t)) {
    cnt_bad_len = cnt_bad_len + 1;
    cnt_last_bad_len = len;
    return;
  }
  if (crc8(data, sizeof(imu_pkt_t) - 1, 0) != data[sizeof(imu_pkt_t) - 1]) {
    cnt_bad_crc = cnt_bad_crc + 1;
    return;
  }
  imu_pkt_t p;
  memcpy(&p, data, sizeof(p));
  if (p.stick_id > PROTO_STICK_RIGHT) {
    cnt_bad_id = cnt_bad_id + 1;
    return;
  }
  uint8_t id = p.stick_id;

  // Count lost packets from the seq number (first packet starts the count)
  if (cb_have_seq[id]) {
    uint8_t missing = (uint8_t)(p.seq - cb_last_seq[id] - 1);
    if (p.seq == cb_last_seq[id]) cnt_dup[id] = cnt_dup[id] + 1;
    else if (missing) cnt_gap[id] = cnt_gap[id] + missing;
  }
  cb_last_seq[id] = p.seq;
  cb_have_seq[id] = true;
  cnt_rx[id] = cnt_rx[id] + 1;

  if (xQueueSend(imu_q, &p, 0) != pdTRUE) cnt_q_full = cnt_q_full + 1;

  // Remember who sent it so the haptic reply goes back to that stick
  portENTER_CRITICAL(&mac_mux);
  if (!rx_mac_learned[id] || memcmp(rx_mac[id], info->src_addr, 6) != 0) {
    memcpy(rx_mac[id], info->src_addr, 6);
    rx_mac_learned[id] = true;
    rx_mac_changed[id] = true;
  }
  portEXIT_CRITICAL(&mac_mux);
}

static void print_mac(const uint8_t *m) {
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
}

static bool add_peer(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) return true;
  esp_now_peer_info_t info;
  memset(&info, 0, sizeof(info));
  memcpy(info.peer_addr, mac, 6);
  info.channel = WIFI_CHANNEL;
  info.ifidx = WIFI_IF_STA;
  info.encrypt = false;
  return esp_now_add_peer(&info) == ESP_OK;
}

// Register each stick's MAC as a unicast peer once the callback has seen it (or it changed)
static void update_peers() {
  for (int id = 0; id < 2; id++) {
    uint8_t mac[6];
    bool changed = false;
    portENTER_CRITICAL(&mac_mux);
    if (rx_mac_changed[id]) {
      memcpy(mac, rx_mac[id], 6);
      rx_mac_changed[id] = false;
      changed = true;
    }
    portEXIT_CRITICAL(&mac_mux);

    if (changed) {
      int other = 1 - id;
      bool other_uses_old = peer_ok[other] && memcmp(peer_mac[other], peer_mac[id], 6) == 0;
      if (peer_ok[id] && memcmp(peer_mac[id], mac, 6) != 0 && !other_uses_old) {
        esp_now_del_peer(peer_mac[id]);   // stick changed MAC, drop the old peer
      }
      memcpy(peer_mac[id], mac, 6);
      peer_ok[id] = false;
      peer_pending[id] = true;
      peer_retry_ms[id] = millis() - 1000;  // try right away
      Serial.printf("[hub] stick %d MAC learned: ", id);
      print_mac(mac);
      Serial.println();
    }

    if (peer_pending[id] && millis() - peer_retry_ms[id] >= 1000) {
      peer_retry_ms[id] = millis();
      if (add_peer(peer_mac[id])) {
        peer_ok[id] = true;
        peer_pending[id] = false;
      } else {
        Serial.printf("[hub] stick %d: esp_now_add_peer failed, haptics use broadcast for now\n", id);
      }
    }
  }
}

// Send one haptic packet to its stick: unicast if we know the stick, else broadcast
static void relay_haptic(const haptic_pkt_t *h) {
  uint8_t id = h->stick_id;
  bool unicast = peer_ok[id];
  const uint8_t *dst = unicast ? peer_mac[id] : BROADCAST;
  esp_err_t r = esp_now_send(dst, (const uint8_t *)h, sizeof(haptic_pkt_t));
  if (r == ESP_OK) cnt_hap_ok++;
  else cnt_hap_send_err++;
  Serial.printf("[hub] hit from Nucleo -> stick %d: drive=0x%02X duration=%dms seq=%d via %s%s\n",
                id, h->drive, h->duration_ms, h->seq, unicast ? "unicast" : "broadcast",
                r == ESP_OK ? "" : " (send error)");
}

static void print_stats() {
  for (int i = 0; i < 2; i++) {
    uint32_t rx = cnt_rx[i];
    uint32_t pps = rx - dbg_prev_rx[i];
    dbg_prev_rx[i] = rx;
    if (!dbg_seen[i]) {
      Serial.printf("[hub] stick %d: nothing received yet\n", i);
      continue;
    }
    const imu_pkt_t &m = dbg_last[i];
    Serial.printf("[hub] stick %d: %lu pkt/s seq=%u gaps=%lu dup=%lu mac=",
                  i, (unsigned long)pps, m.seq, (unsigned long)cnt_gap[i], (unsigned long)cnt_dup[i]);
    print_mac(peer_mac[i]);
    Serial.printf("%s | a(g)=%.2f %.2f %.2f g(dps)=%.0f %.0f %.0f btn=%d\n",
                  peer_ok[i] ? "" : " (no peer)",
                  m.ax / 2048.0f, m.ay / 2048.0f, m.az / 2048.0f,
                  m.gx / 16.4f, m.gy / 16.4f, m.gz / 16.4f, m.buttons);
  }
  Serial.printf("[hub] rx reject: len=%lu (last %d) crc=%lu id=%lu | queue drops=%lu | frames fwd=%lu\n",
                (unsigned long)cnt_bad_len, (int)cnt_last_bad_len, (unsigned long)cnt_bad_crc,
                (unsigned long)cnt_bad_id, (unsigned long)cnt_q_full, (unsigned long)cnt_fwd);
  Serial.printf("[hub] haptic: relayed=%lu bad crc=%lu bad type=%lu bad id=%lu send errors=%lu\n",
                (unsigned long)cnt_hap_ok, (unsigned long)cnt_hap_bad_crc, (unsigned long)cnt_hap_bad_type,
                (unsigned long)cnt_hap_bad_id, (unsigned long)cnt_hap_send_err);
}

void setup() {
  // Debug serial, with a buffer so the stats lines don't stall loop()
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);

  // Link to the STM32, buffers set before begin so writes don't block
  Serial2.setTxBufferSize(1024);
  Serial2.setRxBufferSize(512);
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  imu_q = xQueueCreate(IMU_Q_DEPTH, sizeof(imu_pkt_t));
  if (imu_q == NULL) {
    Serial.println("[hub] xQueueCreate failed");
    while (true) delay(1000);
  }

  // Wi-Fi station, not connected, fixed on channel 1
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  delay(500);
  Serial.printf("\n[hub] my MAC %s, wifi channel %d, Serial2 %d 8N1 RX=GPIO%d TX=GPIO%d\n",
                WiFi.macAddress().c_str(), (int)WiFi.channel(), UART_BAUD, UART_RX_PIN, UART_TX_PIN);
  Serial.printf("[hub] my MAC must equal HUB_MAC %s in the stick firmware\n", HUB_MAC_STR);

  // Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  esp_now_register_recv_cb(OnDataRecv);

  // Broadcast peer, used for haptics until a stick's MAC is known
  if (!add_peer(BROADCAST)) {
    Serial.println("Failed to add broadcast peer");
  }
  Serial.println("[hub] ESP-NOW ready, stats print once a second");
}

void loop() {
  // 1. Forward every queued IMU packet as one 21 byte frame
  imu_pkt_t p;
  while (xQueueReceive(imu_q, &p, 0) == pdTRUE) {
    uint8_t frame[IMU_FRAME_LEN];
    size_t n = build_imu_frame(&p, frame);
    Serial2.write(frame, n);   // one write per frame so frames never interleave
    cnt_fwd++;
    dbg_last[p.stick_id] = p;
    dbg_seen[p.stick_id] = true;
  }

  // 2. Add or update unicast peers for the sticks
  update_peers();

  // 3. Haptic frames from the STM32
  while (Serial2.available() > 0) {
    switch (parser.feed((uint8_t)Serial2.read())) {
    case PARSE_OK:        relay_haptic(&parser.pkt); break;
    case PARSE_BAD_TYPE:  cnt_hap_bad_type++; break;
    case PARSE_BAD_CRC:
    case PARSE_BAD_INNER: cnt_hap_bad_crc++; break;
    case PARSE_BAD_ID:    cnt_hap_bad_id++; break;
    default: break;
    }
  }

  // DEBUG: once a second
  if (millis() - dbg_last_print >= 1000) {
    dbg_last_print = millis();
    print_stats();
  }
  delay(1);
}
