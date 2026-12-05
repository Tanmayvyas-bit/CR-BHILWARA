#pragma once

// ============================================================
// CHETRIKA RAYZ PHASE SWAPPER - FIRMWARE CONFIGURATION
// ============================================================
// All hardware pins and timing are set here.
// ============================================================

// Raise before every build you upload. Swapper versions must not collide
// with DTMS versions: the website stores both in one list, keyed by version.
// Use 1.x for the swapper (DTMS uses 2.x).
#ifndef FW_VERSION
#define FW_VERSION "1.3.0"
#endif

// The swapper does not check for updates on its own; it is only updated by
// an `ota` command from the website that names a version. Upload swapper
// builds on the "rc" channel so they never become the latest "stable"
// build, which is what DTMS boards install automatically.
#define FW_CHANNEL "rc"

// Board type. OTA refuses any image built for another type (see ota.h).
#define FW_DEVICE_TYPE "SWAPPER"

// ============================================================
// SERVER / DEVICE
// ============================================================

#ifndef API_SERVER
#define API_SERVER "https://api.chetrikarayz.in"
#endif

// One key shared by every device built without an override. Set a real key
// per device or batch with -DDEVICE_API_KEY=\"...\" before field use.
#ifndef DEVICE_API_KEY
#define DEVICE_API_KEY "cms-device-key-default"
#endif

#define API_DATA_PATH         "/api/data?api_key=" DEVICE_API_KEY
#define API_HEARTBEAT_PATH    "/api/heartbeat?api_key=" DEVICE_API_KEY
#define API_RESET_ENERGY_PATH "/api/iot/reset-energy?api_key=" DEVICE_API_KEY
#define API_DEVICE_PHASE_PATH "/api/device/phase"
#define API_FW_CHECK_PATH     "/api/iot/firmware/check"
#define API_FW_STATUS_PATH    "/api/iot/firmware/status"
#define API_COMMANDS_PATH     "/api/commands"

// ============================================================
// PIN MAP
// ============================================================
//
// GPIO 16  -> R relay      (active LOW: LOW = relay on)
// GPIO 17  -> Y relay
// GPIO 18  -> B relay
//
// GPIO 36  <- R feedback   (active LOW: LOW = contactor closed)
// GPIO 39  <- Y feedback   GPIO 34, 36 and 39 are input-only and have no
// GPIO 34  <- B feedback   internal pull-ups; the board has external ones.
//
// GPIO 26  <- PZEM TX      (ESP32 RX)
// GPIO 27  -> PZEM RX      (ESP32 TX)
//
// GPIO 32  <- A7677S TX    (ESP32 RX)
// GPIO 33  -> A7677S RX    (ESP32 TX)
//
// GPIO 2   -> status LED
// USB      -> serial console, 115200 baud
// ============================================================

#define RELAY_R_PIN 16
#define RELAY_Y_PIN 17
#define RELAY_B_PIN 18

#define FB_R 36
#define FB_Y 39
#define FB_B 34

#define FEEDBACK_ON  LOW
#define FEEDBACK_OFF HIGH

#define PZEM_RX_PIN 26
#define PZEM_TX_PIN 27

#define GSM_RX 32
#define GSM_TX 33

#define LED_PIN 2

#define SERIAL_BAUD 115200

// ============================================================
// SWITCHING / FEEDBACK
// ============================================================

// Time all relays stay off between releasing one phase and closing the next.
#define DEFAULT_SWITCH_DELAY_MS 3000
// Time allowed for a closed contactor's feedback to appear.
#define FEEDBACK_TIMEOUT_MS 1500
// Pause after energising a relay before checking the outputs.
#define FEEDBACK_SETTLE_MS 100
// A mismatch between feedback and the commanded phase must last this long
// before it is reported, so contact bounce and noise are ignored.
#define FEEDBACK_MISMATCH_DEBOUNCE_MS 1000

// ============================================================
// LOOP TIMING
// ============================================================

#define PZEM_READ_INTERVAL_MS     1000UL
// Readings are kept through this many failed reads in a row before being
// reported as 0, so one noisy frame does not look like a power loss.
#define PZEM_MAX_FAILED_READS     3

#define TELEMETRY_INTERVAL_MS     10000UL
#define COMMAND_INTERVAL_MS       10000UL
#define HEARTBEAT_INTERVAL_MS     60000UL
#define GSM_RETRY_INTERVAL_MS     30000UL

// ============================================================
// GSM / APN
// ============================================================

#define DEFAULT_GSM_APN "airtelgprs.com"
