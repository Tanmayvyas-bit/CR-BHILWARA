# Phase Swapper Firmware Architecture

This describes the swapper firmware in [`swapper/`](../swapper). It shares its modem, OTA, watchdog and device-ID code with the DTMS firmware; see [the DTMS doc](dtms-technical-firmware-architecture.md) for how those parts work.

## 1. What the device does

The swapper connects one load to one of three phases (R, Y or B) through three contactors, or disconnects it. It is controlled from the website over a SIMCom A7677S cellular modem, checks every contactor's feedback, and measures the switched output with one PZEM-004T v3 meter.

```mermaid
flowchart LR
    S[R / Y / B supply] --> C[3 contactors]
    C --> L[Load]
    E[ESP32] -- relay outputs --> C
    C -- feedback contacts --> E
    L --- P[PZEM-004T on the output]
    P -- Modbus, UART2 --> E
    E -- AT commands, UART1 --> G[A7677S modem]
    G -- HTTPS over cellular --> B[Backend API]
```

## 2. Hardware and pins

All pins are set in `swapper/firmware.h`.

| Function | ESP32 pins | Notes |
|---|---|---|
| Relays R / Y / B | 16 / 17 / 18 | Active LOW (LOW = relay on) |
| Feedback R / Y / B | 36 / 39 / 34 | Active LOW (LOW = contactor closed). Input-only pins with no internal pull-ups; the board has external ones |
| PZEM (UART2) | RX 26, TX 27 | 9600 baud. Powered from the switched output, so it stops answering when the output is off |
| Modem (UART1) | RX 32, TX 33 | 921600 baud (falls back to 115200), 16 KB RX buffer |
| Status LED | 2 | Solid: online. Blinking: modem offline |
| Serial console | USB | 115200 baud |

## 3. Files

| File | Contents |
|---|---|
| `swapper.ino` | Settings, commands, telemetry, scheduling loop, serial console |
| `firmware.h` | Version, board type, pins, timing, server URL, API key and paths |
| `swapper_relay.h` | Switching sequence, feedback checks and fault tracking |
| `pzem_local.h` | Meter reading |
| `data_types.h` | `CT_RATIO` (1 on the swapper) |
| `simcom_gsm.h`, `ota.h`, `watchdog.h`, `device_id.h` | Shared with DTMS (identical copies, checked by `tests/check_shared.sh`) |

## 4. Switching

A swap (`switchToPhase`) runs this sequence:

1. Switch every relay off.
2. Wait the switch delay (default 3 s, adjustable 0.5–30 s).
3. Check every contactor's feedback reads open. If one still reads closed, stop: no new contactor is closed, so a stuck contactor cannot short two phases.
4. For R, Y or B: switch that relay on, wait 100 ms, and check that exactly one relay output is on.
5. Wait up to 1.5 s for that contactor's feedback. If it does not appear, switch everything off.

The phase is saved to NVS only after a verified switch. During the switch delay the load is unpowered.

`safetyCheck()` runs every loop pass and switches everything off if more than one relay output is ever on.

## 5. Faults

A fault is recorded when a swap fails, or when the feedback disagrees with the commanded phase for more than 1 s between swaps (shorter mismatches are treated as contact bounce).

| Fault | Meaning |
|---|---|
| `<P> contactor did not release` | During a swap, contactor P still read closed after its relay was released. No new contactor was closed |
| `<P> contactor did not close` | During a swap, contactor P's feedback never appeared. All relays were switched off |
| `<P> contactor dropped out` | Between swaps, the commanded contactor's feedback went off |
| `<P> contactor closed but not commanded` | Between swaps, a contactor that should be open read closed |
| `more than one relay output on` | All relays were switched off |

Faults are reported as `fault: true` and `fault_reason` in telemetry (the website then shows the swapper as faulted) and by the `STATUS` serial command. They stay recorded until a `clear_fault` command (or `CLEAR` on the serial console) finds the feedback matching the commanded phase again, or a swap completes and is verified. Clearing does not switch any relay.

Monitoring between swaps only reports; it does not switch relays.

## 6. Start-up

1. Switch all relays off and arm the task watchdog (120 s).
2. Load settings from NVS: APN, switch delay, energy offset, boot counter.
3. Restore the phase saved before the reboot, before the modem starts, so the load is back as soon as possible.
4. Start the modem (waits up to 30 s for it to boot after power-on, then 20 s for the SIM).
5. Fetch `GET /api/device/phase` and apply the server's switch delay, and its phase if it is R, Y or B. `NONE` is ignored, because the server also returns `NONE` when it has no record for the device.

Any reboot (OTA, restart command, watchdog) drops the load for the boot time plus the switch delay, because relay outputs turn off during a reset.

## 7. Network

One request per loop pass:

| Task | Interval |
|---|---|
| Telemetry (`POST /api/data`) | 10 s, plus right after a phase change |
| Command poll (`GET /api/commands/:id`) | 10 s |
| Heartbeat (`POST /api/heartbeat`) | 60 s |
| Modem retry | 30 s, while the modem is down |

A command queued on the website takes effect within about 10–25 s, plus the switch delay. Requests that the server rejects (4xx) do not restart the modem.

**Telemetry** sends `current_phase` (R/Y/B/NONE), `voltage`, `current`, `power`, `energy`, `frequency`, `pf`, `meter_valid`, `fault`, `fault_reason` (when faulted) and the three feedback states. The server uses `current_phase` to store the reading under the right phase and to update the swapper on the dashboard. When the meter stops answering (output off), readings are sent as 0 after 3 failed reads in a row.

**Heartbeat** sends version, phase, fault, free memory, uptime, signal strength, reset reason and boot count.

## 8. Commands

Each command is acknowledged with `POST /api/commands/:id/result`.

| Command | Action |
|---|---|
| `swap_phase` | Switch to `params.phase` (R, Y, B or NONE). Reports the fault reason on failure |
| `set_switch_delay` | Set `params.delay_ms` (500–30000), saved to NVS |
| `clear_fault` | Clear a recorded fault if the feedback now matches. Does not switch relays |
| `reset_energy` | Zero the reported energy (saved to NVS) and reset the server's total |
| `restart` | Acknowledge, then reboot |
| `ota` | Install the firmware in `params` (see below), acknowledge, reboot |
| Others | Acknowledged as failed (unsupported) |

## 9. OTA updates

The swapper uses the DTMS OTA code: 32 KB chunks received into RAM, a framing check per chunk, re-fetch of bad chunks, SHA-256 check of the whole image, and the device-type check, so only images built as `SWAPPER` are installed.

The swapper does **not** check for updates on its own; it only installs a build when an `ota` command arrives (by command poll or in a telemetry reply). OTA is refused while a relay fault is recorded. The relays keep their state during the download, then the board reboots.

Releasing a swapper build:

1. Raise `FW_VERSION` in `swapper/firmware.h`. Use 1.x versions: the website stores DTMS and swapper builds in one list, keyed by version, and DTMS uses 2.x.
2. Run `tests/run.sh`.
3. Arduino IDE: **Sketch → Export Compiled Binary**, and use the `.bin` without `bootloader`, `partitions` or `merged` in its name.
4. Website → Firmware → Upload New on the **`rc`** channel. Never `stable`: DTMS boards install the latest `stable` build on their own.
5. Push an `ota` command to the swapper with `{"version":"1.x.y"}`.

Swapper builds from before v1.3.0 have no device-type marker and cannot be installed by v1.3.0 or later.

## 10. Saved settings (NVS)

| Namespace / key | Contents |
|---|---|
| `swapper/lastPhase` | Phase restored at boot |
| `swapper/delay` | Switch delay |
| `swapper/apn` | Cellular APN |
| `swapper/eoff` | Energy offset set by `reset_energy` |
| `swapper/boots` | Boot counter |
| `dtms-ota/sha`, `dtms-ota/rejsha` | Last installed and last refused OTA image (shared OTA code) |

## 11. Serial console

115200 baud. Type `HELP`.

| Command | Action |
|---|---|
| `R`, `Y`, `B`, `OFF` | Switch phase |
| `SWAP <R\|Y\|B>` | Same as `R` / `Y` / `B` |
| `STATUS` | Relays, feedback, fault, network, meter |
| `CLEAR` | Clear a fault if the feedback now matches |
| `DATA` | Meter readings |
| `GSM` | Modem status; restarts the modem if offline |
| `APN <apn>` | Set and save the APN, restart the modem |
| `DELAY <ms>` | Set and save the switch delay (500–30000) |
| `RESTART` | Reboot |

## 12. Tests

`tests/run.sh swapper` runs the swapper suite: simulated contactors (that can stick closed, fail to close, drop out or bounce), a simulated meter and modem, and the real `swapper.ino`. It checks swaps, every fault case, that two relays or two contactors are never on together, boot restore, meter readings with the output off, OTA (including refusing a DTMS image and refusing during a fault), that no automatic update check runs, timing, modem start-up and watchdog feed gaps.

## 13. Known limitations

- The server's TLS certificate is not verified, and one API key is shared by all devices (see the DTMS doc).
- Faults between swaps are reported but no automatic action is taken.
- The loop is single-threaded: feedback monitoring pauses during network requests (3–5 s) and an OTA download (minutes).
