# Pipeline test mode (contract)

Test builds for checking that both sticks, the hub and the STM32 work at the same time.
Normal builds are unchanged: every test feature is inside `#if TEST_MODE` (sticks, hub)
or `#if DIAG_STATS` (STM32), and both default to 0. Wire formats are exactly PROTOCOL.md v2.

## 1. Build targets

| Board | Normal build | Test build |
|---|---|---|
| Left stick | `pio run -e left_stick` | `pio run -e left_stick_test` (`-DSTICK_ID=0 -DTEST_MODE=1`) |
| Right stick | `pio run -e right_stick` | `pio run -e right_stick_test` (`-DSTICK_ID=1 -DTEST_MODE=1`) |
| Hub (disk1) | `pio run -e esp32doit-devkit-v1` | `pio run -e hub_test` (`-DTEST_MODE=1`) |
| STM32 | CubeIDE / CMake | set `#define DIAG_STATS 1` in main.c (default 0) |

## 2. Test commands carried in normal haptic packets

No new packet types. The hub sends test commands as ordinary `haptic_pkt_t` (5 bytes, own CRC)
with values that are harmless on normal stick firmware: `drive = 0x80` is "motor off".
STM32 hit buzzes have `duration_ms` 100..160 (HAPTIC_MS), never 0 or 0xFF, so they never look like these.

| Command | stick_id | drive | duration_ms | seq | Normal stick does | Test stick does |
|---|---|---|---|---|---|---|
| ECHO | target | 0x80 | 0 | seq of the IMU packet being echoed | writes "off", nothing moves | round-trip time for that seq |
| BURST_START | target | 0x80 | 0xFF | burst number | writes "off" for 255 ms, nothing moves | starts a burst (section 3) |
| real hit | target | 0xC0..0xFF | 100..160 | STM32 haptic seq | buzzes | buzzes and counts `hit_rx` |

## 3. Stick test mode (TEST_MODE=1)

- Boot line (one line, exact keys):
  `TEST BOOT role=LEFT id=0 mac=AC:27:6E:7D:6C:A4 hub=B0:3F:D3:51:EC:AC ch=1 peer=ok imu=ok imu_chip=MPU6500 drv=ok i2c=0x5A,0x68`
  (`role` LEFT/RIGHT, `imu` ok/missing, `imu_chip` MPU6500/none, `drv` ok/missing, `i2c` = addresses found by a bus scan, or `none`).
  The sticks use an MPU6500 (WHO_AM_I 0x70, accel + gyro only) at I2C 0x68; the DRV2605L is at 0x5A.
- IMU missing: do not block. Send synthetic samples (deterministic pattern) so the radio path
  can still be tested; `imu=synthetic` in STAT lines.
- Normal stream: one `imu_pkt_t` every 10 ms, as in normal firmware. Remember the send time of
  each seq (table of 256) for round-trip times.
- ECHO received: rtt = now - send time of that seq (ignore if older than 500 ms or unknown).
- BURST_START received, or `b` typed on the stick's USB serial: send `BURST_N = 200` packets
  every `BURST_PERIOD_US = 2000` (500 Hz), then go back to 10 ms. seq keeps counting as usual.
- `r` typed on USB serial: reset counters.
- Once a second, one line, cumulative counters since boot or last reset:
  `STAT stick=L t_ms=12345 sent=1000 send_ok=998 send_fail=2 send_err=0 echo_rx=990 rtt_us_min=1800 rtt_us_avg=2600 rtt_us_max=9000 hit_rx=0 bursts=1 burst=idle imu=ok i2c_err=0`
  (`stick` L or R; `send_ok`/`send_fail` from the ESP-NOW send callback; `send_err` = esp_now_send
  returned an error; rtt fields 0 when there is no echo yet; `burst` idle/active.)

## 4. Hub test mode (TEST_MODE=1)

- Boot line: `TEST BOOT role=HUB mac=B0:3F:D3:51:EC:AC ch=1 uart=460800`
- ECHO on by default: for every IMU packet forwarded to the STM32, send ECHO back to that stick
  (from loop(), not the ESP-NOW callback). `e` on USB serial toggles echo.
- `b` on USB serial: BURST_START to both sticks back-to-back (unicast if the MAC is known,
  else broadcast with the stick_id set). `r` resets counters.
- Collision counter `both_2ms`: packets from L and R that arrive within 2000 us of each other
  (timestamped in the receive callback).
- UART health: `uart_min_free` = lowest `Serial2.availableForWrite()` seen; a frame is never
  partly written (skip and count `uart_skip` if there is not room for the whole 21-byte frame).
- Once a second, one line, cumulative:
  `STAT hub t_ms=12345 L_rx=1000 L_gap=0 L_miss=0 L_dup=0 L_peer=ok R_rx=1000 R_gap=0 R_miss=0 R_dup=0 R_peer=ok both_2ms=37 qdrop=0 fwd=2000 uart_skip=0 uart_min_free=900 echo=on echo_tx=2000 echo_err=0 hap_from_stm=4 hap_relay_L=2 hap_relay_R=2 hap_bad=0 bursts=1`
  (`*_gap` = number of gaps, `*_miss` = total missing packets in those gaps.)

## 5. STM32 diagnostics (DIAG_STATS=1)

- Once a second on LPUART1 (115200, ST-Link virtual COM port), one line, cumulative:
  `STAT stm t_ms=12345 rx_bytes=42000 good=2000 crc=0 icrc=0 type=0 id=0 qdrop=0 L_rx=1000 R_rx=1000 L_gap=0 L_miss=0 R_gap=0 R_miss=0 rst=0 hits_L=2 hits_R=2 hap_sent=4 hap_drop=0 play_kick=1 play_snare=1 play_hat=1 play_tom=1 play_crash=0 play_double=0`
- `rst` counts RX restarts after UART errors (0 when healthy).
- With DIAG_STATS=0 the firmware is unchanged.

## 6. Pass criteria (tools/pipeline_test.py)

| Check | Pass |
|---|---|
| Identity | left boot `role=LEFT id=0`, right `role=RIGHT id=1`, the two MACs differ, both `hub=` equal the hub's `mac=` |
| Peers | `peer=ok` on both sticks, `L_peer=ok` and `R_peer=ok` on the hub |
| Steady rate | hub L_rx and R_rx each grow 90..110 per second |
| Loss | (L_miss + R_miss) / (L_rx + R_rx + L_miss + R_miss) < 1 % |
| Echo | each stick echo_rx / send_ok >= 98 %, rtt_us_avg < 10000 |
| Burst | during a burst each stick's packets at the hub grow by >= 95 % of BURST_N, `both_2ms` grows |
| Hub health | qdrop = 0, uart_skip = 0, hap_bad = 0 |
| STM32 (if attached) | good grows with hub fwd (within 1 %), crc = icrc = 0, qdrop = 0, hap_drop = 0 |
