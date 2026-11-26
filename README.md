# ESP32-C6 ArduPilot MAVLink flight logger

An ESP32-C6 on a spare flight-controller UART records two files per session onto a microSD card:

| File | Contents |
|---|---|
| `LOGS/NNNNNNNN.BIN` | The ArduPilot DataFlash log, streamed by the FC's MAVLink logging backend (`LOG_BACKEND_TYPE = 2`). It is the same format as an on-board SD log and opens in Mission Planner and UAV Log Viewer. |
| `LOGS/NNNNNNNN.tlog` | Every MAVLink packet received during the session, each prefixed with an 8-byte big-endian microsecond Unix timestamp. This is Mission Planner's telemetry-log format. |

File numbers are sequential (`00000001`, `00000002`, …). Files are created with `O_EXCL`, so an existing file is never overwritten.

Target setup: FlyingRC F4Wing Mini, ArduPlane 4.7.2, UART4 (= SERIAL3) at 115200 8N1, MAVLink 2, FC sysid 1 / compid 1.

---

## Hardware and wiring

* **ESP32-C6 board.** Seeed XIAO ESP32C6 (the default build). An Espressif ESP32-C6-DevKitC-1 pinout is also provided.
* **microSD.** Adafruit 4682 breakout (3 V only), used in SPI mode. The ESP32-C6 has no SDMMC host, so SDIO is not an option.
* **FC link.** UART4 of the F4Wing Mini, 3.3 V logic.

> **UART number.** The ESP32-C6 has only two HP UARTs (UART0, UART1); there is no UART2. The console uses the USB-Serial-JTAG port, so the FC link uses **UART1** by default. Change it with `-D FC_UART_NUM=0` if needed.

```
 F4Wing Mini                 Seeed XIAO ESP32C6                  Adafruit 4682 (SPI)
 ┌──────────┐                ┌────────────────────┐              ┌──────────┐
 │ 5V (BEC) ├───────────────►│ 5V            3V3  ├─────────────►│ 3V   (3.3 V ONLY)
 │ GND      ├────────────────┤ GND           GND  ├──────────────┤ GND      │
 │ TX4      ├───────────────►│ D7 RX (GPIO17)  D8 ├─────────────►│ CLK      │
 │ RX4      │◄───────────────┤ D6 TX (GPIO16)  D9 │◄─────────────┤ SO       │
 └──────────┘  115200 8N1    │                D10 ├─────────────►│ SI       │
   UART4 = SERIAL3           │                 D3 ├─────────────►│ CS       │
                             └────────────────────┘              │ DET  n/c │
                                                                 └──────────┘
```

### Seeed XIAO ESP32C6 (env `xiao_esp32c6`, default)

| Signal | XIAO pin | GPIO |
|---|---|---|
| FC link RX (from FC TX4) | D7 / RX | 17 |
| FC link TX (to FC RX4) | D6 / TX | 16 |
| SD CLK | D8 | 19 |
| SD SO (MISO) | D9 | 20 |
| SD SI (MOSI) | D10 | 18 |
| SD CS | D3 | 21 |
| Status LED | on-board yellow | 15 (active low) |

The XIAO's RF switch (GPIO3/GPIO14) is set up by the Arduino board support at boot (on-board antenna). If you fit an antenna to the U.FL connector, tick **Use external antenna** on the settings page. GPIO9 (BOOT button) and GPIO15 (LED) are strapping pins and are left alone otherwise.

### ESP32-C6-DevKitC-1 (env `esp32c6`)

| Signal | ESP32-C6 pin | Connects to |
|---|---|---|
| FC link RX | **GPIO4** | F4Wing Mini **TX4** |
| FC link TX | **GPIO5** | F4Wing Mini **RX4** |
| GND | GND | FC GND (common ground is required) |
| SD CLK | GPIO21 | breakout **CLK** |
| SD MISO | GPIO20 | breakout **SO** |
| SD MOSI | GPIO19 | breakout **SI** |
| SD CS | GPIO18 | breakout **CS** |
| SD power | **3V3** | breakout **3V** (never 5 V) |
| SD GND | GND | breakout **GND** |
| Status LED | GPIO8 | on-board WS2812 RGB LED |

GPIO16/17 (the "TX/RX" pins) are wired to the DevKit's USB-UART bridge, which is why the FC link avoids them.

### Power

Feed the ESP32 board's 5 V (or VIN) pin from the FC's 5 V BEC pad, and power the SD breakout from the ESP32's 3V3 pin. The ESP32 and the SD card together draw about 100–150 mA peak during SD writes. The breakout's `DET` (card detect) pin is not used.

Every pin, the UART number, the SPI clock (`SD_SPI_HZ`, default 20 MHz; use 10 MHz for long jumper wires) and the LED type are `#define`s in [src/esp/board_config.h](src/esp/board_config.h). Override any of them with `build_flags` in [platformio.ini](platformio.ini), for example `-D FC_UART_RX_PIN=6`.

---

## Build and flash

PlatformIO with the [pioarduino](https://github.com/pioarduino/platform-espressif32) platform, pinned to 55.03.37 (Arduino-ESP32 3.3.7 / ESP-IDF 5.5). The official espressif32 platform has no Arduino 3.x and so cannot target the C6.

```powershell
pio run -t upload                          # XIAO ESP32C6 (default; WiFi page while disarmed)
pio run -e xiao_esp32c6_nowifi -t upload   # XIAO, radio never used
pio run -e esp32c6 -t upload               # ESP32-C6-DevKitC-1 pinout instead
pio device monitor                         # status console, 115200
```

First flash of a new XIAO: if the upload cannot find the port, hold **BOOT**, tap **RESET**, release BOOT, and upload again.

On Windows, run `pio` from PowerShell or cmd, **not Git Bash/MSYS**. pioarduino's tool installer refuses to run under MSYS. A failed install leaves `tool-esptoolpy` broken for every project ("No module named 'esptool'"), and running the build once from PowerShell repairs it.

| Environment | Board | WiFi | Flash used (3 MB app partition) |
|---|---|---|---|
| `xiao_esp32c6` (default) | XIAO ESP32C6 | web page while disarmed | 35 % |
| `esp32c6` | ESP32-C6-DevKitC-1 | web page while disarmed | 36 % |
| `esp32c6_nowifi` / `xiao_esp32c6_nowifi` | as above | none | 11 % |
| `native` | host PC | – | simulator for tests (see [Testing](#testing)) |

The firmware uses Arduino's `huge_app` partition table (one 3 MB app, no over-the-air updates). Both boards have at least 4 MB of flash.

---

## ArduPilot parameters

| Parameter | Value | Why |
|---|---|---|
| `SERIAL3_PROTOCOL` | `2` | MAVLink 2 on UART4 |
| `SERIAL3_BAUD` | `115` | 115200 baud |
| `LOG_BACKEND_TYPE` | `2` | MAVLink logging backend only (use `3` to also keep the FC's own flash/SD log) |
| `LOG_MAV_RATEMAX` | `10` | Caps each streamed log message at 10 Hz. 115200 baud is about 11 KB/s, shared with telemetry. |
| `LOG_DISARMED` | `0` | Log only around armed time |
| `LOG_FILE_DSRMROT` | `1` | **Recommended.** Stops all logging after the post-disarm period, so the logger closes the file and the next flight gets a new file pair. Without it, ArduPilot keeps sending "critical" messages while disarmed and consecutive flights can end up in one file. |
| `LOG_BITMASK` | `11062` | Medium attitude, GPS, CTUN, NTUN, mission commands, battery, TECS and RC in/out: what takeoff and landing tuning needs. Add `16384` if a rangefinder is used for landing. Fast attitude and IMU are pointless at a 10 Hz cap and cost bandwidth. |
| `MAV2_EXTRA1` | `10` | ATTITUDE |
| `MAV2_EXTRA2` | `5` | VFR_HUD |
| `MAV2_RC_CHAN` | `5` | RC_CHANNELS, SERVO_OUTPUT_RAW |
| `MAV2_EXTRA3` | `2` | **Must be ≥ 1.** Carries SYSTEM_TIME, which the logger needs for GPS time in the tlog. |
| `MAV2_RAW_SENS`, `MAV2_EXT_STAT`, `MAV2_POSITION` | `2` | |
| `MAV2_RAW_CTRL`, `MAV2_PARAMS`, `MAV2_ADSB` | `0` | |

**Which `MAVn_` prefix applies.** `MAVn_*` belongs to the *n*-th MAVLink port in SERIAL order. SERIAL3 is `MAV2_` only if exactly one MAVLink port comes before it (usually SERIAL0/USB). If SERIAL1 or SERIAL2 also runs MAVLink (a telemetry radio, for example), the logger port becomes `MAV3_`. Check in Mission Planner which `MAVn_` group follows the port.

`LOG_MAV_BUFSIZE` (default 8 KiB, about 40 blocks) is the FC-side buffer. Leave it unless the FC's `DMS` log messages show drops.

---

## Status LED

Priority is top to bottom (an SD error masks everything else).

The XIAO has a single yellow LED, so the pattern is what counts; the DevKitC-1's RGB LED adds a colour.

| State | Pattern | RGB colour (DevKitC-1 only) |
|---|---|---|
| **SD error** (no card, mount failed, write error) | fast strobe, 10 Hz | red |
| **Logging** (session open) | on, with a 100 ms off-blink every second | green |
| **FC heartbeat seen**, not logging | slow blink, 1 Hz (500 ms on / 500 ms off) | yellow |
| **No FC heartbeat** (none for 3 s) | one 100 ms blip every 2 s | blue |

## Console

USB serial, 115200. Every 5 s the logger prints a status line, plus one line per event (session open/close, SD mount/error, GPS time valid, FC reboot, orphan stream):

```
fc:ok(armed) log:ON file:00000007 seq:5310 bin:1062200B tlog:1405311B | rx pkts:31012 blk:5333 ack:5333
nack:12 rec:12 aband:0 dup:9 miss:0 | hold:0 drop bin:0B tlog:0B orphan:0 | sd:ok err:0 remount:0 late:3
sync_max:41ms queue:0/40960 | uart_ovf:0 crc_err:0 gps_time:yes
```

`nack`/`rec`/`aband` count gaps that were requested, recovered, or given up. `hold` counts ACKs withheld while the SD queue was full; the FC resends those blocks, so nothing is lost. `drop` is data actually lost. `orphan` counts blocks from a log the logger did not see start.

The logger also sends short `STATUSTEXT`s ("Logger: log closed (idle) 5333 blk, 12 NACK, 0 lost", "Logger: SD card error"). These show up in the GCS messages tab and in the FC's own log.

---

## How it works

```
 FC UART4 ──► UART1 driver ring (8 KB) ──► fc_link task (prio 12)
                                            ├─ MAVLink parser (official C library, ardupilotmega)
                                            ├─ LogReceiver: START/STOP, ACK, NACK, HEARTBEAT 1 Hz
                                            └─ push records ─► SpscRing 40 KB (lock-free, never blocks)
                                                                    │
                                              sd_write task (prio 6)◄┘
                                               └─ LogWriter: BIN window 12.8 KB, tlog buffer 8 KB,
                                                  fsync every 2 s, remount on error ──► microSD (SPI)
```

### Protocol

The protocol follows `AP_Logger_MAVLink.cpp` (Plane-4.7.2) and MAVProxy's `mavproxy_dataflash_logger.py`.

* **Start.** While no session is open, the logger sends `REMOTE_LOG_BLOCK_STATUS(seqno = 2147483646 START, ACK)` once a second, as sysid 1 / compid 191. The FC records that sender as its client and sends `REMOTE_LOG_DATA_BLOCK`s (from compid 110) from seqno 0.
* **Addressing.** START, STOP, ACK and NACK are all addressed to **1/1**, the FC itself. With an exact match, ArduPilot's router handles the message locally and never forwards it to the telemetry radio.
* **ACK.** Every block is ACKed immediately from the UART task. The ACK path never touches the SD card.
* **Placement.** A block is written at offset `seqno × 200`. Out-of-order and repeated blocks land in the right place. Late resends are written in place after their window has been flushed. A hole that is never filled stays zero.
* **NACK.** Same policy as MAVProxy. Every seqno skipped over is NACKed, then re-NACKed at most every 100 ms, and abandoned once the newest block is 200 ahead or after 60 s. A token bucket (100/s, burst 20) means heavy loss cannot flood the link.
* **Back-pressure.** If the SD queue is full, the ACK is **withheld**. The FC keeps the block and resends it 100 ms later, so a slow card loses nothing. If the queue stays full for 3 s, blocks are ACKed and dropped (and counted), so the FC never hits its 10 s client timeout.

### Sessions (one BIN + tlog pair each)

* **Open.** A session opens when block 0 arrives. If blocks 1–63 arrive first because block 0 was lost or reordered, the session still opens and block 0 is NACKed.
* **Close after blocks stop.** If no blocks arrive for **10 s**, the logger closes the files and sends **STOP then START**. The STOP is required: the MAVLink backend ignores disarm rotation and keeps the same log, so without it the next flight would continue the old log. The next flight then starts a fresh log at seqno 0 with full FMT headers. ArduPilot keeps logging for 15 s after a disarm (and after any failed arming attempt), so **a file closes about 25 s after disarm**. Re-arming sooner continues the same file.
* **Seqno restart.** Block 0 arriving more than 3 s after the session's first block 0 means the FC started a new log: the logger closes the current file and opens a new one.
* **FC reboot.** If `SYSTEM_TIME.time_boot_ms` goes backwards, the logger closes the file and sends START immediately rather than waiting 10 s.
* **FC dropped the logger while armed.** ArduPilot drops its logging client if `last ACK + 10 s < last send`. That check runs once a second, so after any quiet spell over 10 s (a long wait disarmed) the first block sent at arming can trip it before the logger's ACK arrives. If the FC heartbeat says armed but no blocks have arrived for 2 s, the logger sends START again; the FC's new log goes into a new file. At most a few seconds are lost, not the flight.
* **Orphan stream.** This happens if the ESP32 rebooted mid-flight: blocks arrive with a high seqno and no session open. The data cannot be parsed without its FMT headers, so the logger sends STOP+START to get a complete new log.
* **Stale blocks.** For 0.5 s after a STOP, blocks still in flight from the old log are ignored.

### tlog timestamps

Each packet is stamped when it is parsed. Once the FC reports valid GPS time (`SYSTEM_TIME.time_unix_usec`), stamps are `local monotonic clock + offset`. Before that they are boot-relative. If GPS time arrives during a session, the writer rewrites every earlier stamp in place, 4 KB per pass while it keeps writing new data, so the whole file ends up in Unix time. With `LC_TLOG_INCLUDE_LOG_BLOCKS 1` (the default), the tlog also contains the REMOTE_LOG_DATA_BLOCK packets; set it to 0 to roughly halve the tlog size.

### SD card robustness

* `fsync` on both files every 2 s while armed and every 0.5 s while disarmed (both adjustable), so a crash or power cut loses at most that much.
* Any I/O error closes the files, unmounts, and retries the mount every 3 s. Until then incoming data is discarded and counted, and ACKs keep flowing so the FC link stays healthy. After a successful remount the logger STOP/STARTs the FC, so logging resumes in a new, complete file pair.
* While idle, the card is probed every 5 s (best effort), so a missing card shows on the LED before the next flight.

### What can still be lost

* The FC only sends **full** 200-byte blocks, so the last <200 bytes written before a session ends are never transmitted (normally post-landing data).
* Blocks the FC itself drops when its 8 KB buffer overflows. These show as `dropped` in the FC's `DMS` log messages.

---

## Getting the logs off

1. **WiFi (default firmware).** About 5 s after the FC disarms (or straight away with no FC connected), the logger starts a WiFi network:
   * network **`ArduLogger`**, password **`ardulogger`** (both changeable in Settings)
   * open **http://192.168.4.1/**: a table of logs (newest first) with download links for the `.BIN` and `.tlog`, their sizes, free card space and a **Delete** button per log (asks for confirmation; deletes both files)
   * the log being recorded is marked "recording" and can be neither downloaded nor deleted
   * the moment the FC reports armed, WiFi switches off, so the radio never runs in flight
2. **SD card.** Power off, take the card out, copy the `LOGS` folder with a card reader.

Mission Planner's "download logs via MAVLink" cannot reach these files: that request goes to the FC, which does not have them.

Then open the `.BIN` in Mission Planner (DataFlash Logs → Review a Log) or https://plot.ardupilot.org, and the `.tlog` in Mission Planner's Telemetry Logs tab.

## Settings page

http://192.168.4.1/settings (no password; anyone on the logger's WiFi can change them). Settings apply immediately and are kept in flash across reboots; **Restore defaults** returns to the values below.

| Setting | Default | Range | What it does |
|---|---|---|---|
| Save to card while armed | 2000 ms | 200–10000 | How often buffered data is flushed (`fsync`) in flight. |
| Save to card while disarmed | 500 ms | 200–10000 | Flushes more often on the ground, so unplugging the battery right after landing loses at most this much. |
| Close the file after no data for | 10 s | 3–120 | Idle timeout. ArduPilot keeps logging 15 s after disarm, so with the defaults a file closes about 25 s after landing. |
| Close the file after disarm | 0 (off) | 0–120 s | Closes the file this long after disarm, cutting off the rest of ArduPilot's post-disarm logging. See below. |
| Put DataFlash blocks in the tlog | on | on/off | Off makes the tlog about half the size; the `.BIN` is unaffected. |
| Network name / password | ArduLogger / ardulogger | 1–32 chars / empty or 8–63 | Saving a change restarts WiFi; reconnect with the new details. |
| Use external antenna (XIAO) | off | on/off | Switches the XIAO's RF switch to the U.FL connector. Only with an antenna fitted. |
| Turn WiFi on after disarm | 5 s | 0–120 s | Delay so a quick re-arm does not toggle the radio. |

`/status.json` returns all counters and the current settings.

**Unplugging the battery before the file is closed is safe.** Both files are saved (data and directory entry) every 500 ms while disarmed, so a file that was never "closed" opens normally and loses at most the last half second. "Close the file after disarm" is only needed if you want each file to end at a fixed time after landing; it sends STOP to the FC, which drops the rest of the post-disarm logging. The FC then starts its next log straight away (it is still in its post-disarm window); with this setting on, that log is not idle-closed until the FC has armed, so it becomes the next flight's file instead of a few-second stub.

## Testing

Everything below lives in [harness/](harness/). Install the Python requirements with `pip install -r harness/requirements.txt` (pymavlink, pyserial).

### 1. Host simulator (no hardware)

`pio run -e native` builds **the same `LogReceiver` / `LogWriter` / ring code** as the firmware into a PC program. It uses TCP in place of the UART and a directory in place of the SD card, with the same two-thread split. It can also inject slow-SD stalls and SD I/O failures.

```powershell
pio run -e native
python harness/run_sim_tests.py --bin path\to\some.BIN
```

`run_sim_tests.py` runs every scenario, each against a fresh simulator, and then runs `verify_logs.py` on the output:

| Scenario | What it does |
|---|---|
| clean | no faults |
| lossy | 5 % drop, 2 % corruption, 5 % reorder, 3 % duplication, 3 % ACK loss |
| brutal | 20 % / 5 % / 10 % / 10 % / 10 % |
| reboot | FC reboots half way; the logger must re-START within 3 s; expects a prefix file plus a complete file |
| restart0 | FC restarts its log at seqno 0 half way; expects two files |
| orphan | FC is already streaming at seqno 5000 to the logger; the logger must STOP+START |
| gpsdelay | no GPS time for 15 s; the tlog must end up entirely in Unix time |
| stall | the SD writer freezes 2.5 s every 3 s; ACKs are withheld; nothing may be lost |
| sdfail | SD writes fail for 4 s mid-log; the logger must restart the log into a new complete file |
| realrate | lossy, at the real 11 KB/s link rate |
| silentdrop | the FC (armed) silently drops the logger half way; it must re-START within ~2 s and the new log must be complete |
| disarmclose | close-after-disarm = 3 s: STOP ~3 s after disarm, the FC's next log is held open while disarmed, and becomes the second complete file |

### 2. Real ESP32 through a USB-serial adapter

Wire a 3.3 V USB-serial adapter in place of the FC: adapter TX → ESP32 FC-RX pin, adapter RX ← ESP32 FC-TX pin, GND ↔ GND.

```powershell
python harness/fc_sim.py --port COM7 --bin source.BIN --scenario lossy
```

`fc_sim.py` impersonates the FC as AP_Logger_MAVLink does it: pending/sent/retry queues, 100 ms resends, NACK→retry, a 40-block buffer and the 10 s client timeout, plus HEARTBEAT/SYSTEM_TIME/ATTITUDE telemetry. It checks the logger's HEARTBEAT (1/191, ONBOARD_CONTROLLER, AUTOPILOT_INVALID, about 1 Hz), the addressing, ACK latency, spurious NACKs, NACKs for blocks lost on the wire, and the idle STOP→START.

Afterwards, put the SD card in the PC (or use the WiFi page) and compare:

```powershell
python harness/fc_sim.py --port COM7 --bin source.BIN --scenario lossy --recorded-dir E:\LOGS
python harness/verify_logs.py E:\LOGS
```

`--recorded-dir` compares the new `.BIN` files byte for byte with the source (zero-padded to a whole block).

### 3. ArduPilot SITL end to end (Linux / WSL)

```bash
./waf configure --board sitl && ./waf plane          # in an ArduPilot checkout
ARDUPILOT=~/ardupilot PYTHON=~/venv/bin/python harness/sitl/run_sitl_e2e.sh sitl_out
```

The script starts ArduPlane SITL with [harness/sitl/logger_test.parm](harness/sitl/logger_test.parm) and connects the host build of the logger to a SITL serial port. It then flies two arm → takeoff → disarm cycles with [sitl_flight.py](harness/sitl/sitl_flight.py) and verifies the result against SITL's own file log (`LOG_BACKEND_TYPE 3`). In SITL the simulated GPS occupies SERIAL3, so the logger is on **SERIAL4** there.

To drive the real ESP32 from SITL instead, route a SITL serial port to the USB-serial adapter:

```bash
sim_vehicle.py -v ArduPlane -A "--serial4=uart:/dev/ttyUSB0:115200" \
  --add-param-file harness/sitl/logger_test.parm
```

Under WSL, attach the adapter with `usbipd` first.

### 4. Viewers

* `mavlogdump.py 00000001.BIN` and `mavlogdump.py 00000001.tlog` both run inside `verify_logs.py`.
* Open the `.BIN` in Mission Planner (DataFlash Logs → Review a Log) or at https://plot.ardupilot.org (UAV Log Viewer).
* Open the `.tlog` in Mission Planner (Telemetry Logs → Tlog > KML or Graph, or replay it from the Flight Data screen).

---

## Troubleshooting the FC link

The console status line and the web page show the raw byte count from the FC (`rx bytes`) next to the parsed packets (`pkts`) and CRC errors (`crc_err`).

| What you see | Cause | Fix |
|---|---|---|
| `fc:none`, `rx bytes:0` | Nothing arrives on the ESP32's RX pin | TX and RX swapped (FC TX must go to the ESP32 RX pin), missing common GND, or the wired pads are not the SERIAL port set to MAVLink |
| `rx bytes` climbing, `pkts:0`, `crc_err` climbing | Wrong baud rate or protocol on that FC port | `SERIALn_BAUD = 115`, `SERIALn_PROTOCOL = 2` on the port actually wired |
| `pkts` climbing, `log:off` | Link fine; the FC is not logging yet | Normal while disarmed with `LOG_DISARMED = 0`; arm to start a log |

Board pad labels vary between vendors. If a known-good wiring shows `rx bytes:0`, swapping TX and RX is the first thing to try; it is harmless at 3.3 V.

## Pre-flight checklist

1. Before flying, run `run_sim_tests.py` and the USB-serial harness with a **real** .BIN from this airframe.
2. On the bench with the FC: yellow 1 Hz blink means FC heartbeat seen. Arm with props off: the LED goes green and the console shows `log:ON` with `seq` increasing. Disarm and wait about 25 s: the LED goes yellow and the console shows `log closed (idle)`.
3. Check that the file opens in Mission Planner and that `nack`, `aband` and `drop` stay at or near 0 on the console.
4. Format the card FAT32 (cards up to 32 GB are simplest). Use a reputable card: write-latency spikes are what `hold`/`sync_max` measure.

---

## Project layout

```
platformio.ini              environments (esp32c6, xiao_esp32c6, *_wifi, native)
src/esp/                    ESP32 app: tasks, UART, SD (SPI), LED, console
  web_ui.cpp                WiFi AP, log list/download/delete, settings page
  settings.*                settings kept in flash (NVS)
src/host/sim_main.cpp       host simulator (TCP + directory) for tests
lib/logger_core/src/        portable core, shared by firmware and simulator
  log_receiver.*            protocol: sessions, START/STOP, ACK/NACK, tlog stamps
  gap_tracker.*             missing-block tracking and NACK pacing
  log_writer.*              BIN window, tlog buffer and time fix-up, fsync, error/remount
  spsc_ring.h               lock-free UART-task -> SD-task queue
  lc_config.h               every tunable (timeouts, sizes, rates)
lib/mavlink_c/              official MAVLink C headers, generated by ArduPilot Plane-4.7.2's own mavgen
harness/                    fc_sim.py, verify_logs.py, run_sim_tests.py, sitl/
```
