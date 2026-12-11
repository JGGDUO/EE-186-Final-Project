// This is the DevkitV1 Receiver Chip (hub, "disk1")
// Bridge only: sticks -> ESP-NOW -> UART frames -> STM32, and STM32 haptic frames -> ESP-NOW -> one stick.
// No hit detection here, see PROTOCOL.md for every byte.

#include <Arduino.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFi.h>
#include <string.h>
#include <esp_timer.h>

#define WIFI_CHANNEL 1
#define UART_BAUD    460800
#define UART_RX_PIN  4      // <- STM32 PD5 (USART2_TX)
#define UART_TX_PIN  5      // -> STM32 PD6 (USART2_RX)
#define IMU_Q_DEPTH  32

// Pipeline test build (TESTING.md section 4), set by the hub_test env. 0 = normal bridge.
#ifndef TEST_MODE
#define TEST_MODE 0
#endif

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
volatile uint32_t cnt_miss[2] = {0, 0};    // missing seq numbers per stick (total)
volatile uint32_t cnt_dup[2] = {0, 0};     // same seq twice in a row
volatile uint32_t cnt_bad_len = 0;
volatile int     cnt_last_bad_len = 0;
volatile uint32_t cnt_bad_crc = 0;
volatile uint32_t cnt_bad_id = 0;
volatile uint32_t cnt_q_full = 0;
uint8_t cb_last_seq[2];                    // callback only
bool cb_have_seq[2] = {false, false};      // callback only

#if TEST_MODE
// TEST: more callback counters (callback only increments them)
volatile uint32_t cnt_gap[2] = {0, 0};     // number of gaps (each gap may miss several packets)
volatile uint32_t cnt_both_2ms = 0;        // packet arrived < 2000 us after the other stick's last one
int64_t cb_last_us[2] = {0, 0};            // callback only: arrival time of last packet per stick
bool cb_have_us[2] = {false, false};       // callback only
#define BOTH_WINDOW_US 2000
#endif

// Counters written by loop()
uint32_t cnt_fwd = 0;                      // IMU frames written to Serial2
uint32_t cnt_hap_ok = 0;                   // haptic packets relayed
uint32_t cnt_hap_bad_crc = 0;              // frame or inner crc failed
uint32_t cnt_hap_bad_type = 0;             // unknown type/len
uint32_t cnt_hap_bad_id = 0;
uint32_t cnt_hap_send_err = 0;             // esp_now_send failed

#if TEST_MODE
// TEST: loop() counters
uint32_t t_uart_skip = 0;                  // IMU frames not written: no room for all 21 bytes
uint32_t t_uart_min_free = 0;              // lowest Serial2.availableForWrite() seen
bool     t_echo_on = true;                 // 'e' toggles
uint32_t t_echo_tx = 0;                    // ECHO esp_now_send returned ESP_OK
uint32_t t_echo_err = 0;                   // ECHO esp_now_send returned an error (e.g. NO_MEM)
uint32_t t_hap_from_stm = 0;               // valid haptic frames parsed from the STM32
uint32_t t_hap_relay[2] = {0, 0};          // of those, esp_now_send ESP_OK per stick
uint32_t t_hap_bad = 0;                    // bad type/len, frame crc, inner crc or stick id
uint32_t t_bursts = 0;                     // BURST_START commands ('b'), also the burst number

// Callback counters are never written by loop(); 'r' saves a baseline and STAT prints the difference
struct cb_snap_t {
  uint32_t rx[2], gap[2], miss[2], dup[2], both, qdrop;
};
cb_snap_t t_base;

static void cb_snapshot(cb_snap_t *s) {
  for (int i = 0; i < 2; i++) {
    s->rx[i] = cnt_rx[i];
    s->gap[i] = cnt_gap[i];
    s->miss[i] = cnt_miss[i];
    s->dup[i] = cnt_dup[i];
  }
  s->both = cnt_both_2ms;
  s->qdrop = cnt_q_full;
}
#endif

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

#if TEST_MODE
  // TEST: did the other stick's last packet arrive less than 2 ms ago?
  int64_t now_us = esp_timer_get_time();
  if (cb_have_us[1 - id] && now_us - cb_last_us[1 - id] < BOTH_WINDOW_US) cnt_both_2ms = cnt_both_2ms + 1;
  cb_last_us[id] = now_us;
  cb_have_us[id] = true;
#endif

  // Count lost packets from the seq number (first packet starts the count)
  if (cb_have_seq[id]) {
    uint8_t missing = (uint8_t)(p.seq - cb_last_seq[id] - 1);
    if (p.seq == cb_last_seq[id]) cnt_dup[id] = cnt_dup[id] + 1;
    else if (missing) {
      cnt_miss[id] = cnt_miss[id] + missing;
#if TEST_MODE
      cnt_gap[id] = cnt_gap[id] + 1;
#endif
    }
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
#if TEST_MODE
  if (r == ESP_OK) t_hap_relay[id]++;
#endif
  Serial.printf("[hub] hit from Nucleo -> stick %d: drive=0x%02X duration=%dms seq=%d via %s%s\n",
                id, h->drive, h->duration_ms, h->seq, unicast ? "unicast" : "broadcast",
                r == ESP_OK ? "" : " (send error)");
}

#if !TEST_MODE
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
                  i, (unsigned long)pps, m.seq, (unsigned long)cnt_miss[i], (unsigned long)cnt_dup[i]);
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
#endif

#if TEST_MODE
// TEST: send one test command as an ordinary haptic packet (TESTING.md section 2).
// Unicast if the stick's peer is registered, else broadcast with stick_id set.
// Never waits or retries: an error (e.g. ESP_ERR_ESPNOW_NO_MEM, send queue full) is returned.
static esp_err_t send_test_cmd(uint8_t id, uint8_t drive, uint8_t duration_ms, uint8_t seq) {
  haptic_pkt_t h;
  h.stick_id = id;
  h.drive = drive;
  h.duration_ms = duration_ms;
  h.seq = seq;
  h.crc = crc8((const uint8_t *)&h, sizeof(h) - 1, 0);
  const uint8_t *dst = peer_ok[id] ? peer_mac[id] : BROADCAST;
  return esp_now_send(dst, (const uint8_t *)&h, sizeof(h));
}

// ECHO: drive off, duration 0, seq = the IMU seq being echoed
static void send_echo(const imu_pkt_t *p) {
  if (send_test_cmd(p->stick_id, PROTO_RTP_OFF, 0, p->seq) == ESP_OK) t_echo_tx++;
  else t_echo_err++;
}

// BURST_START to both sticks back-to-back: drive off, duration 0xFF, seq = burst number
static void send_burst() {
  t_bursts++;
  uint8_t n = (uint8_t)t_bursts;
  esp_err_t rl = send_test_cmd(PROTO_STICK_LEFT, PROTO_RTP_OFF, 0xFF, n);
  esp_err_t rr = send_test_cmd(PROTO_STICK_RIGHT, PROTO_RTP_OFF, 0xFF, n);
  Serial.printf("[hub] BURST_START %u: L %s (%s) R %s (%s)\n", n,
                rl == ESP_OK ? "ok" : "err", peer_ok[0] ? "unicast" : "broadcast",
                rr == ESP_OK ? "ok" : "err", peer_ok[1] ? "unicast" : "broadcast");
}

static void test_reset() {
  cb_snapshot(&t_base);
  cnt_fwd = 0;
  t_uart_skip = 0;
  t_uart_min_free = (uint32_t)Serial2.availableForWrite();
  t_echo_tx = 0;
  t_echo_err = 0;
  t_hap_from_stm = 0;
  t_hap_relay[0] = t_hap_relay[1] = 0;
  t_hap_bad = 0;
  t_bursts = 0;
}

static const char *peer_str(int id) {
  if (peer_ok[id]) return "ok";
  return peer_pending[id] ? "pending" : "none";
}

// One STAT line, cumulative since boot or 'r' (TESTING.md section 4, exact keys)
static void print_stat_line() {
  cb_snap_t c;
  cb_snapshot(&c);
  Serial.printf("STAT hub t_ms=%lu"
                " L_rx=%lu L_gap=%lu L_miss=%lu L_dup=%lu L_peer=%s"
                " R_rx=%lu R_gap=%lu R_miss=%lu R_dup=%lu R_peer=%s"
                " both_2ms=%lu qdrop=%lu fwd=%lu uart_skip=%lu uart_min_free=%lu"
                " echo=%s echo_tx=%lu echo_err=%lu"
                " hap_from_stm=%lu hap_relay_L=%lu hap_relay_R=%lu hap_bad=%lu bursts=%lu\n",
                (unsigned long)millis(),
                (unsigned long)(c.rx[0] - t_base.rx[0]), (unsigned long)(c.gap[0] - t_base.gap[0]),
                (unsigned long)(c.miss[0] - t_base.miss[0]), (unsigned long)(c.dup[0] - t_base.dup[0]), peer_str(0),
                (unsigned long)(c.rx[1] - t_base.rx[1]), (unsigned long)(c.gap[1] - t_base.gap[1]),
                (unsigned long)(c.miss[1] - t_base.miss[1]), (unsigned long)(c.dup[1] - t_base.dup[1]), peer_str(1),
                (unsigned long)(c.both - t_base.both), (unsigned long)(c.qdrop - t_base.qdrop),
                (unsigned long)cnt_fwd, (unsigned long)t_uart_skip, (unsigned long)t_uart_min_free,
                t_echo_on ? "on" : "off", (unsigned long)t_echo_tx, (unsigned long)t_echo_err,
                (unsigned long)t_hap_from_stm, (unsigned long)t_hap_relay[0], (unsigned long)t_hap_relay[1],
                (unsigned long)t_hap_bad, (unsigned long)t_bursts);
}

// Single-key commands on USB serial: e = echo on/off, b = burst, r = reset counters
static void test_keys() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c == 'e') {
      t_echo_on = !t_echo_on;
      Serial.printf("[hub] echo %s\n", t_echo_on ? "on" : "off");
    } else if (c == 'b') {
      send_burst();
    } else if (c == 'r') {
      test_reset();
      Serial.println("[hub] counters reset");
    }
  }
}
#endif

void setup() {
  // Debug serial, with a buffer so the stats lines don't stall loop()
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);

  // Link to the STM32, buffers set before begin so writes don't block
  Serial2.setTxBufferSize(1024);
  Serial2.setRxBufferSize(512);
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
#if TEST_MODE
  test_reset();
#endif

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
#if TEST_MODE
  Serial.printf("TEST BOOT role=HUB mac=%s ch=%d uart=%d\n",
                WiFi.macAddress().c_str(), (int)WiFi.channel(), UART_BAUD);
#endif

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
#if TEST_MODE
    // TEST: never write part of a frame and never block; skip it if the whole frame won't fit
    uint32_t room = (uint32_t)Serial2.availableForWrite();
    if (room < t_uart_min_free) t_uart_min_free = room;
    if (room < n) {
      t_uart_skip++;
      continue;
    }
#endif
    Serial2.write(frame, n);   // one write per frame so frames never interleave
    cnt_fwd++;
#if TEST_MODE
    if (t_echo_on) send_echo(&p);   // round-trip check, from loop() not the callback
#endif
    dbg_last[p.stick_id] = p;
    dbg_seen[p.stick_id] = true;
  }

  // 2. Add or update unicast peers for the sticks
  update_peers();

  // 3. Haptic frames from the STM32
  while (Serial2.available() > 0) {
    parse_result_t res = parser.feed((uint8_t)Serial2.read());
    switch (res) {
    case PARSE_OK:        relay_haptic(&parser.pkt); break;
    case PARSE_BAD_TYPE:  cnt_hap_bad_type++; break;
    case PARSE_BAD_CRC:
    case PARSE_BAD_INNER: cnt_hap_bad_crc++; break;
    case PARSE_BAD_ID:    cnt_hap_bad_id++; break;
    default: break;
    }
#if TEST_MODE
    if (res == PARSE_OK) t_hap_from_stm++;
    else if (res != PARSE_NONE) t_hap_bad++;
#endif
  }

#if TEST_MODE
  test_keys();
#endif

  // DEBUG: once a second
  if (millis() - dbg_last_print >= 1000) {
    dbg_last_print = millis();
#if TEST_MODE
    print_stat_line();
#else
    print_stats();
#endif
  }
  delay(1);
}
