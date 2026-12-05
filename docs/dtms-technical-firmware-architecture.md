# DTMS Firmware Architecture

This describes the DTMS firmware in [`Dtms/`](../Dtms). That folder is the only source of the DTMS firmware. The `include/` folder at the repository root is an older set of headers that no sketch compiles, and it does not match `Dtms/`. Do not edit DTMS code there.

## 1. What the device does

One ESP32 reads four PZEM-004T v3 energy meters (R, Y and B phases plus neutral), sends the readings to the backend over a SIMCom A7677S cellular modem every 10 seconds, and accepts remote commands and over-the-air (OTA) firmware updates. Local status is available on the USB serial console.

```mermaid
flowchart LR
    M[4 x PZEM-004T v3] -- Modbus, UART2 --> E[ESP32]
    E -- AT commands, UART1 --> G[A7677S modem]
    G -- HTTPS over cellular --> B[Backend API]
    E -- USB serial --> S[Serial console]
```

## 2. Hardware and pins

| Function | ESP32 pins | Settings |
|---|---|---|
| PZEM bus (UART2) | RX 16, TX 17 | 9600 baud. All 4 meters share the bus, addressed 0x01 (R), 0x02 (Y), 0x03 (B), 0x04 (neutral) |
| Modem (UART1) | RX 25, TX 26 | 921600 baud (falls back to 115200 and upgrades), 16 KB RX buffer |
| Serial console | USB | 115200 baud |

Current, power and energy are multiplied by `CT_RATIO` (40, in `data_types.h`) for the current transformers.

## 3. Files

| File | Contents |
|---|---|
| `Dtms.ino` | Version, scheduling loop, meter reading, telemetry, commands, serial console, self-restart |
| `firmware.h` | Version fallback, board type, modem pins, server URL, API key, APN and endpoint paths |
| `simcom_gsm.h` * | Modem bring-up, HTTP POST/GET over AT commands, response parsing, streaming download |
| `ota.h` * | OTA download, verification, device-type check and flashing, plus the update check |
| `watchdog.h` * | Task watchdog setup for Arduino-ESP32 core 2.x and 3.x/4.x |
| `device_id.h` * | 12-hex-digit device ID from the ESP32's factory MAC address |
| `data_types.h` | Meter reading structure and `CT_RATIO` |
| `serial_print.h` | Meter reading printout for the serial console |

\* Shared with the swapper firmware. Arduino only compiles files inside a sketch's own folder, so `Dtms/` and `swapper/` each hold an identical copy, and `tests/check_shared.sh` (run by CI) fails if they differ. To change one, edit it in either folder and copy it to the other. Board-specific settings (`GSM_RX`, `GSM_TX`, `FW_DEVICE_TYPE`) live in each sketch's `firmware.h`.

## 4. Start-up

1. Arm the task watchdog (section 8).
2. Load persistent state from NVS: boot counter and energy offsets.
3. Read all four meters once, so `S` on the console shows readings while the modem starts.
4. Bring up the modem: find the baud rate, wait for the SIM, wait for network registration (up to about 100 s), activate the data connection, start the HTTP service.

When the power supply is switched on, the ESP32 and the modem start together, and the A7677S needs roughly 10-20 s before it answers. So the first bring-up keeps probing at 921600 and 115200 baud for up to 30 s (`GSM_BOOT_TIMEOUT_MS`), reopening the port at each rate, and waits up to 20 s for the SIM. A USB serial monitor hides this: opening the port resets the ESP32 long after the modem has booted.

If the modem fails, the device keeps reading meters and retries the modem every 30 s.

## 5. Main loop and timing

The loop reads the meters every second and runs at most one network request per pass. The modem handles one request at a time, and each takes 3 to 5 s over cellular.

| Task | Interval | Notes |
|---|---|---|
| Meter read | 1 s | Delayed while a network request is in progress |
| Telemetry (`POST /api/data`) | 10 s | Fixed schedule measured from the start of the previous send |
| Command poll (`GET /api/commands/:id`) | 30 s | |
| Heartbeat (`POST /api/heartbeat`) | 60 s | |
| Firmware check (`POST /api/iot/firmware/check`) | 6 h | Fallback for OTA commands missed while offline |
| Modem retry | 30 s | Only while the modem is down |

Telemetry runs on a fixed schedule: each send is due 10 s after the previous one started, so request time is not added to the interval. If more than one slot is missed (modem outage, OTA), the schedule restarts from that moment instead of sending a burst. A command poll or heartbeat that is overdue by a full extra interval runs before telemetry, so a slow network cannot starve them. The serial line `[MAIN] Data sent OK (3.2 s)` shows each POST's duration; the 10 s interval can only be met while that stays well under 10 s.

The backend calculates energy from power and the real time between readings, so small variations in the interval do not affect kWh totals.

## 6. Talking to the backend

All requests go to `API_SERVER` over HTTPS through the modem. The device authenticates with `DEVICE_API_KEY` in the `api_key` query parameter.

**Telemetry** sends `v1..v3`, `i1..i3`, `p1..p3`, `e1..e3`, `f1..f3`, `pf1..pf3` and `i_n`. A meter that does not answer is sent as `null`.

**Heartbeat** sends firmware version, free memory, uptime, signal strength in dBm (`AT+CSQ`), reset reason and boot count.

**Failed requests.** A 4xx response means the server is reachable but rejected the request (for example a wrong API key, or a reading over the backend's 300 V / 200 A limit). The modem is left running and the status code is shown by the `S` console command. Anything else (no response, timeout, 5xx) is treated as a link failure and the modem is restarted.

**Reading responses.** The modem's `+HTTPACTION` line reports a body length, but reports 0 when it does not know the length in advance. 0 is treated as unknown, and up to 4 KB is read.

## 7. Remote commands

Commands arrive in the command poll reply, as `{"command":{"id","type","params"}}`. Each one is acknowledged with `POST /api/commands/:id/result` as `executed` or `failed`.

| Command | Action |
|---|---|
| `restart` | Acknowledge, then reboot |
| `ota` | Download, verify and install the firmware in `params`, then reboot (section 8) |
| `reset_energy` | Zero the device's energy offsets (saved to NVS) and call `POST /api/iot/reset-energy`. Reported as `failed` if the server reset fails |
| `clear_logs` | Clear local counters |
| `sync_time` | Report the modem's network time. Reported as `failed` if the modem has no network time yet (it reports a 1970 date until then) |
| Phase-swapper commands | Acknowledged as `failed`, unsupported on DTMS |

## 8. OTA updates

### How an update arrives

- **Command poll:** an `ota` command with `firmware_url`, `version`, `size` and `sha256` in `params`.
- **Telemetry reply:** `POST /api/data` takes any pending `ota` command and returns it in its own reply as `{firmware_url, version, size, sha256}`. Because telemetry runs more often than the command poll, most OTA commands arrive this way.
- **6-hourly check:** if the server's latest build on the `stable` channel has a higher version than `FW_VERSION`, it is installed.

### Download and verification

The image is downloaded in 32 KB chunks using the backend's `?start=&end=` byte ranges. For each chunk:

1. The chunk is received into RAM only. Nothing else (flash writes, serial printing) happens while the modem is sending, because a flash write briefly stops the UART interrupt and lost bytes would corrupt the image.
2. The chunk is checked: the modem's segment framing must be intact and the length must match the requested range. A single lost byte is detected.
3. If the check fails, the chunk is discarded and fetched again from the same offset (up to 5 times). If it passes, it is added to the SHA-256 and written to flash.

After the last chunk, the SHA-256 of the whole image must match the server's. An image without a SHA-256, or with a mismatch, is never booted. A failed attempt is retried from the start up to 3 times. One attempt is limited to 45 minutes, under the backend's 1-hour download link lifetime. Progress and results are reported to `POST /api/iot/firmware/status`.

### Device-type check

The website keeps DTMS and swapper builds in one list and picks updates by channel and version only, so it can offer a board the other board's firmware. Every build contains the marker `CRZ-FW-DEVICE:<type>;` (`DTMS` or `SWAPPER`, set by `FW_DEVICE_TYPE` in `firmware.h`), and an image is installed only if it contains this board's marker. The check runs after the SHA-256 check, on the whole image, so a marker anywhere in the image (including across chunk boundaries) is found.

A refused image is not retried, and its SHA-256 is stored (`dtms-ota/rejsha`) so the 6-hourly check does not download it again. Builds from before this check (v2.2.1 and older) have no marker, so a board running v2.2.2 or later will not install them.

### Reinstall guard

The device stores the SHA-256 of the last image it installed over the air (NVS namespace `dtms-ota`). The 6-hourly check skips an image with that SHA-256. Without this, a build uploaded with a higher version label than the `FW_VERSION` compiled into it would be reinstalled every 6 hours forever. An `ota` command from the website is not affected, so a deliberate reinstall still works.

## 9. Reliability

| Mechanism | What it covers |
|---|---|
| Timeouts on every modem wait | No modem reply can block the loop indefinitely |
| Task watchdog (120 s) | A hang anywhere, including inside a library call. The ESP32 reboots and the next heartbeat reports `task_wdt`. Long waits feed the watchdog; the longest gap between feeds measured in tests is under 8 s |
| Self-restart after 15 min without server contact | A modem or network state that restarting the modem does not fix. Only after the device has reached the server at least once since boot, so a site without coverage keeps reading meters instead of rebooting repeatedly |
| 4xx handling | A rejected request does not restart the modem (section 6) |

## 10. Saved settings (NVS)

| Namespace / key | Contents |
|---|---|
| `dtms/boots` | Boot counter, sent in heartbeats |
| `dtms/eoffR`, `eoffY`, `eoffB` | Energy offsets set by `reset_energy` |
| `dtms-ota/sha` | SHA-256 of the last image installed over the air |
| `dtms-ota/rejsha` | SHA-256 of the last image refused as built for another board type |

## 11. Serial console

115200 baud. Type `H` for help.

| Command | Action |
|---|---|
| `S` | Status: version, modem, signal, boot count, uptime, memory, last send, last API error, all meter readings |
| `T` | Send telemetry now |
| `O` | Run the firmware update check now |
| `G` | Restart the modem |
| `RY` | Reset energy counters on the device and the server |
| `A1`..`A4` | Set the Modbus address of the only meter connected (commissioning) |

## 12. Releasing a new version

1. Raise `FW_VERSION` at the top of `Dtms.ino` so it is higher than every build on the website's `stable` channel. Boards only install a build on their own if its version is higher than the one they run.
2. Run the tests (section 13).
3. In the Arduino IDE: **Sketch → Export Compiled Binary**. Use the `.bin` without `bootloader`, `partitions` or `merged` in its name.
4. Website → Firmware → Upload New, with the same version number on the `stable` channel. It becomes the latest build.
5. Push an `ota` command to one board first and confirm it reports the new version. Other boards pick it up within 6 hours, or immediately through an `ota` command.

Use the `beta` channel for test builds. Boards only check `stable`, so a beta build is only installed through an `ota` command that names its version. Never upload swapper builds on `stable` (the swapper uses `rc`); a swapper build marked latest on `stable` would be refused by every DTMS board, and DTMS boards would get no update until the next DTMS upload.

## 13. Tests

`tests/run.sh` builds the real DTMS and swapper firmware against host stand-ins for the Arduino core and a simulated A7677S modem, then runs each scenario from a fresh boot. Time is simulated, so ten minutes of firmware time run in under a second. It needs Linux (or WSL), `g++` and `libssl-dev`. `tests/run.sh dtms` runs only the DTMS suite.

The DTMS tests cover OTA on a clean link, lost bytes in many positions, an image that cannot be downloaded, a missing SHA-256, the reinstall guard and the device-type check; telemetry timing on normal and slow networks; modem replies without a length or terminator; modem start-up after power-on; and the watchdog feed gaps. They were checked against older revisions of the firmware and fail on the bugs those revisions had.

The GitHub workflow `.github/workflows/dtms-firmware.yml` runs the tests, checks the shared files are identical, and compiles both sketches on Arduino-ESP32 cores 2.0.17, 3.3.13 and 4.0.0 for every change under `Dtms/`, `swapper/` or `tests/`.

## 14. Known limitations

- **The server's TLS certificate is not verified** (`AT+CSSLCFG="authmode",0,0`). The SHA-256 check catches corrupted downloads, but the SHA-256 arrives over the same connection, so it does not stop someone who can intercept the connection from sending their own image. Fixing this needs either the server's CA certificate loaded into the modem, or firmware images signed with a private key that the device checks.
- **One API key for all devices**, compiled into the firmware and sent in the URL.
- **Single-threaded loop.** Meter reads pause during each 3 to 5 s request, and everything pauses during an OTA (several minutes).
- **Heap use over long uptimes is unmeasured.** The code builds strings with Arduino `String`. The heartbeat reports free memory, so watch the Devices page over a week of uptime.
