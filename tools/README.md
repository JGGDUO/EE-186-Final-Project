# tools/

PC-side test tools for the drumsticks. Both need only Python 3 + pyserial, which PlatformIO's
Python already has, so run them with `~/.platformio/penv/bin/python`.

- `live_monitor.py`: live dashboard that shows both sticks at once. Works with normal and test firmware.
- `pipeline_test.py`: automated pass/fail test of sticks -> hub -> STM32 (TESTING.md section 6). Needs the test builds.

Close any other serial monitor (VS Code, `pio device monitor`) first. A port can only be open in one program.

## Finding the ports (macOS)

```sh
ls /dev/cu.usbmodem* /dev/cu.usbserial* /dev/cu.SLAB* 2>/dev/null
```

The XIAO ESP32-C3 sticks show up as `/dev/cu.usbmodem...`. On this Mac the left stick is
`/dev/cu.usbmodem101` and the right stick is `/dev/cu.usbmodem2101`. The hub (ESP32 DevKit)
is usually `/dev/cu.usbserial-...` or `/dev/cu.SLAB_USBtoUART`, and the STM32 ST-Link is another
`/dev/cu.usbmodem...`.

## Live monitor

```sh
~/.platformio/penv/bin/python tools/live_monitor.py
~/.platformio/penv/bin/python tools/live_monitor.py --left /dev/cu.usbmodem101 --right /dev/cu.usbmodem2101 --reboot
~/.platformio/penv/bin/python tools/live_monitor.py --plain | tee sticks.log    # no redraw, for logs
```

Options: `--left`/`--right` (defaults above), `--hub PORT`, `--stm PORT`, `--baud 115200`,
`--reboot` (resets the sticks and hub so the boot lines show up), `--plain`, `--selftest`.
Press Ctrl-C to quit.

The screen redraws twice a second and shows one block per board:
- status: `connected`, `port missing` (unplugged, or the wrong path), `disconnected`, or `no data for N s`
  (the board is hung or is printing nothing);
- `boot:` the `TEST BOOT` fields on a test build (role, id, mac, hub, peer, imu, drv, i2c), or
  `ident:` on a normal build (STICK_ID, side, MAC and hub MAC from the boot messages);
- `radio:` packets/s, send ok % (ESP-NOW ACKs), and on a test build also echo %, RTT avg,
  burst state and imu ok/synthetic;
- `imu:` (normal build only) accel in g, |a| (about 1.00 at rest), gyro in dps, and the CAL button;
- red `!!` warnings: `IMU NOT FOUND (check wiring)`, DRV2605L missing, peer setup failed, the wrong
  STICK_ID on a port, or a MAC that belongs to the other stick (ports swapped);
- the last 3 raw lines from the port.

`--plain` prints every line as `HH:MM:SS.mmm [LEFT ] ...` / `[RIGHT] ...`, with no redraw.

## Flashing the test builds

```sh
cd "Drumstick Sender/Drumstick Sender Main"
pio run -e left_stick_test  -t upload --upload-port /dev/cu.usbmodem101
pio run -e right_stick_test -t upload --upload-port /dev/cu.usbmodem2101

cd "../../Drumstick Receiver/Drumstick Receiver"
pio run -e hub_test -t upload --upload-port /dev/cu.usbserial-XXXX
```

STM32: in `Haptic_Drumsticks_STM32/Core/Src/main.c` set `#define DIAG_STATS 1`, then build and flash
from CubeIDE. The STAT lines come out on LPUART1 (the ST-Link virtual COM port) at 115200.

To go back to normal firmware, flash `left_stick`, `right_stick` and `esp32doit-devkit-v1`, and set
`DIAG_STATS 0`.

## Pipeline test

```sh
# everything attached, with a burst; --reboot captures the TEST BOOT lines
~/.platformio/penv/bin/python tools/pipeline_test.py \
    --left /dev/cu.usbmodem101 --right /dev/cu.usbmodem2101 \
    --hub /dev/cu.usbserial-XXXX --stm /dev/cu.usbmodemXXXX \
    --reboot --burst --duration 20

# only the two sticks
~/.platformio/penv/bin/python tools/pipeline_test.py --left /dev/cu.usbmodem101 --right /dev/cu.usbmodem2101 --reboot --burst

# check the parser/evaluator against built-in synthetic logs (no hardware)
~/.platformio/penv/bin/python tools/pipeline_test.py --selftest
```

What a run does:
1. Opens each port given (DTR/RTS low, so opening does not reset anything). With `--reboot` it resets
   the sticks and the hub with an RTS pulse (not the STM32) and waits for their `TEST BOOT` lines.
   The ESP32-C3 USB port disappears for a moment during the reset; the script reconnects on its own.
2. Steady state for `--duration` seconds (default 20).
3. With `--burst`: sends `b` to the hub, which starts a burst on both sticks. With no hub port, it sends
   `b` to each stick. It then waits about 2 s.
4. Prints the report and saves the logs to `tools/logs/<timestamp>/` (or `--logdir`). For each port it
   writes a `.log` file of timestamped lines and a `.raw` file of raw bytes, plus `report.txt` and
   `meta.json`.

Any boards that are attached can be tested. Checks that need a missing board are `SKIP`, not
`FAIL`. The exit code is 0 only if no check is `FAIL`.

### Reading the report

Each row is `check | result | measured | criterion`. The results are `PASS`, `FAIL`, `SKIP` (a board
is not attached, or the boot line was not seen), and `INFO` (shown, but not judged). The last line is
the summary and lists the checks that failed.

Counters are cumulative on the boards. The script uses the difference between the first and the last
STAT line in the window, so it does not matter if the counters were reset or not. Rates use the
board's own `t_ms`.

| Check | Pass when |
|---|---|
| `port.*` | the port opens, complete STAT lines arrive, and the board doesn't restart or disconnect (except right after `--reboot`) |
| `identity.left/right` | boot `role=LEFT id=0` / `role=RIGHT id=1`, and the STAT `stick=` matches the port |
| `identity.macs_distinct` | the two sticks' `mac=` differ |
| `identity.hub_mac` | both sticks' `hub=` equal the hub's `mac=`. INFO if no hub is attached (it only checks that both sticks agree) |
| `peers.sticks` / `peers.hub` | `peer=ok` on both sticks / `L_peer=ok R_peer=ok` on the hub |
| `rate.L/R` | the hub's `L_rx`/`R_rx` grow 90..110 per second |
| `loss` | (L_miss+R_miss)/(L_rx+R_rx+L_miss+R_miss) < 1 % in the window |
| `echo.L/R` | echo_rx/send_ok >= 98 % and rtt_us_avg < 10000. SKIP if no hub is on the air |
| `burst.L/R` | the hub received >= 190 (95 % of 200) extra packets from that stick, beyond the steady rate |
| `burst.collisions` | `both_2ms` grows during the burst |
| `burst.stick.L/R` | the stick's `bursts` went up and it sent >= 190 extra packets |
| `hub.qdrop/uart_skip/hap_bad` | no growth during the run (from 0 if the board was seen booting) |
| `stm.fwd_match` | STM32 `good`/s is within 1 % of the hub's `fwd`/s |
| `stm.crc/qdrop/hap_drop` | `crc`, `icrc`, `qdrop`, `hap_drop` don't grow |
| `hw.*`, `radio.*`, `hub.info`, `stm.info`, `haptics` | INFO only: IMU/DRV status, send rate and ACK %, UART headroom, hit counts |

With only the sticks and no hub powered, `radio.L/R` show `send_fail` near 100 %. That is expected:
ESP-NOW unicast gets no ACK when there is no hub. If an IMU is missing, the test build sends synthetic
samples (`imu=synthetic`), so the radio path can still be tested. `hw.*` says so.
