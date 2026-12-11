# Drumstick wire protocol (v2)

This is the one definition of every byte that moves between the boards. If code
disagrees with this file, the code is wrong. All three CPUs are little-endian
(ESP32-C3, ESP32, STM32L4R5), so multi-byte fields are little-endian everywhere.

## System

```
 Stick 0 (left)  XIAO ESP32-C3 ─┐  ESP-NOW, Wi-Fi channel 1
 Stick 1 (right) XIAO ESP32-C3 ─┼──────────────▶ Hub (ESP32 DevKit V1, "disk1")
                                │◀──────────────   (MAC B0:3F:D3:51:EC:AC)
                                                     │  UART 460800 8N1
                                                     ▼
                                            STM32L4R5 Nucleo (USART2)
```

**Rule: the STM32 makes every decision. The ESP32s only move data.**

* Sticks read the raw MPU6050 registers and send them unchanged, one sample every 10 ms.
  They do no unit conversion, filtering or hit detection.
* The STM32 does calibration, attitude, drum zones, hit detection, audio, and every
  haptic decision: the exact DRV2605L drive byte and how long to buzz.
* The stick writes the drive byte it receives to the DRV2605L, waits duration_ms,
  then writes 0x80 (no drive).
* The hub is a bridge: it checks lengths/CRCs, adds or removes UART framing, and does
  no other processing.

## Checksum: CRC-8/SMBUS

Polynomial 0x07, initial value 0x00, no reflection, no final XOR.
Check value: CRC over the ASCII bytes `123456789` = **0xF4**.

```c
static uint8_t crc8(const uint8_t *p, size_t n, uint8_t c)   /* call with c = 0 */
{
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++)
      c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}
```

## 1. Uplink IMU packet: stick → hub (ESP-NOW payload, 16 bytes)

```c
#define PROTO_STICK_LEFT   0
#define PROTO_STICK_RIGHT  1
#define PROTO_BTN_CAL      0x01

typedef struct __attribute__((packed)) {
  uint8_t stick_id;          // 0 = left, 1 = right
  uint8_t seq;               // +1 per packet from this stick, wraps 255 -> 0
  uint8_t buttons;           // bit0 = CAL button held (1 = pressed)
  int16_t ax, ay, az;        // raw MPU6050 ACCEL_*OUT registers (0x3B..), +-16 g (2048 LSB/g)
  int16_t gx, gy, gz;        // raw MPU6050 GYRO_*OUT registers (0x43..), +-2000 dps (16.4 LSB/dps)
  uint8_t crc;               // crc8 of bytes 0..14
} imu_pkt_t;                 // sizeof == 16 (static_assert it)
```

Sent unicast to the hub MAC so ESP-NOW retries at the MAC layer. The hub drops a
packet whose length is not 16, whose CRC fails, or whose stick_id is not 0 or 1.

## 2. Downlink haptic packet: STM32 → hub → stick (5 bytes)

```c
#define PROTO_RTP_OFF      0x80   // DRV2605L unsigned open-loop RTP: 0x80 = no drive

typedef struct __attribute__((packed)) {
  uint8_t stick_id;          // which stick should buzz
  uint8_t drive;             // DRV2605L RTP byte, chosen by the STM32 (0x80 = off,
                             // 0xFF = full forward; never below 0x80)
  uint8_t duration_ms;       // buzz length; the stick writes PROTO_RTP_OFF after this
  uint8_t seq;               // +1 per haptic packet from the STM32, wraps
  uint8_t crc;               // crc8 of bytes 0..3
} haptic_pkt_t;              // sizeof == 5 (static_assert it)
```

The STM32 maps hit strength k (1..255) to `drive = 0xC0 + k/4` (0xD0 at the 1.10 g threshold,
k = 64, up to 0xFF) and `duration_ms = 100 + k*60/255` (115..160 ms), so every hit is clearly felt
on the coin ERM. k = 0 would be 0x80 (off).
A new packet during a buzz replaces it (new drive, timer restarts). The stick drops a
packet with drive < 0x80, because that would run the motor in reverse.

The hub sends it unicast to the MAC it last saw sending `imu_pkt_t` with that
stick_id. Before it has seen that stick, it falls back to broadcast FF:FF:FF:FF:FF:FF.
The stick ignores a packet whose length is not 5, whose CRC fails, or whose stick_id
isn't its own.

## 3. UART framing: hub ⇄ STM32 (USART2, 460800 baud, 8N1, no flow control)

Both directions use the same frame:

| byte | value | meaning |
|---|---|---|
| 0 | `0xAA` | start of frame 0 |
| 1 | `0x55` | start of frame 1 |
| 2 | type | `0x01` = IMU (hub → STM32), `0x02` = HAPTIC (STM32 → hub) |
| 3 | len | payload length: 16 for IMU, 5 for HAPTIC |
| 4 .. 4+len-1 | payload | the packet above, byte for byte, its own CRC included |
| 4+len | crc | crc8 of bytes 2 .. 4+len-1 (type, len, payload) |

IMU frame = 21 bytes, HAPTIC frame = 10 bytes.

Receiver rules (both directions):
* Byte-at-a-time state machine: search for `AA 55` (an `AA` while waiting for `55` keeps
  waiting for `55`). A frame whose type/len pair isn't one of the two above is rejected
  at once and the search starts again with the next byte.
* On a frame CRC or inner packet CRC failure, count it and start searching again.
* Each frame is written to the UART in one write call, so frames from the two sticks
  never interleave.

## 4. Test vectors

IMU packet `stick_id=1 seq=0x2A buttons=1 a=(2048,-16,2130) g=(164,-164,0)`:

```
packet (16): 01 2a 01 00 08 f0 ff 52 08 a4 00 5c ff 00 00 c2
frame  (21): aa 55 01 10 01 2a 01 00 08 f0 ff 52 08 a4 00 5c ff 00 00 c2 ca
```

Haptic packet `stick_id=0 drive=0xF2 (k=200) duration_ms=147 seq=7`:

```
packet (5):  00 f2 93 07 71
frame (10):  aa 55 02 05 00 f2 93 07 71 34
```

## 5. Pins and settings

| Board | Item | Value |
|---|---|---|
| Stick (XIAO ESP32-C3) | I2C SDA / SCL | GPIO6 (D4) / GPIO7 (D5); MPU6050 at 0x68, DRV2605L at 0x5A |
| Stick | CAL button | GPIO4 (D2), INPUT_PULLUP, pressed = LOW |
| Stick | STICK_ID | 0 = left, 1 = right; set by the PlatformIO environment: flash `left_stick` or `right_stick` |
| Stick | Hub MAC | `B0:3F:D3:51:EC:AC`; the hub prints its MAC at boot, check that it matches |
| Hub (ESP32 DevKit V1) | Serial2 RX / TX | GPIO4 / GPIO5 |
| Hub | Wiring | hub GPIO5 (TX) → STM32 PD6 (USART2_RX); hub GPIO4 (RX) ← STM32 PD5 (USART2_TX); common GND |
| STM32 | USART2 | 460800 8N1, RX by DMA1_Channel3 circular + idle line |
| STM32 | LPUART1 (debug) | 115200, PG7 TX / PG8 RX (ST-LINK virtual COM) |
| All ESP32s | ESP-NOW | Wi-Fi STA mode, not connected to an AP, channel 1 |
