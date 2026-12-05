#pragma once

// The real version is set at the top of Dtms.ino. This fallback only applies
// if a file includes firmware.h without it.
#ifndef FW_VERSION
#define FW_VERSION          "0.0.0"
#endif
#define FW_CHANNEL          "stable"

// Board type. OTA refuses any image built for another type (see ota.h).
#define FW_DEVICE_TYPE      "DTMS"

// Modem UART pins.
#define GSM_RX              25   // ESP32 RX <- modem TX
#define GSM_TX              26   // ESP32 TX -> modem RX

#ifndef API_SERVER
#define API_SERVER          "https://chetrika-rayz.onrender.com"
#endif
#ifndef DEVICE_ID
#define DEVICE_ID           "SW589724077000"
#endif
#ifndef DEVICE_API_KEY
#define DEVICE_API_KEY      "cms-device-key-default"
#endif

// Cellular APN (copied into gsmAPN at start-up). Override per SIM provider
// with -DGSM_APN="\"jionet\"" etc.
#ifndef GSM_APN
#define GSM_APN             "airtelgprs.com"
#endif

#define API_DATA_PATH         "/api/data?api_key=" DEVICE_API_KEY
#define API_HEARTBEAT_PATH    "/api/heartbeat?api_key=" DEVICE_API_KEY
#define API_FW_CHECK_PATH     "/api/iot/firmware/check"
#define API_FW_STATUS_PATH    "/api/iot/firmware/status"
#define API_COMMANDS_PATH     "/api/commands"
#define API_RESET_ENERGY_PATH "/api/iot/reset-energy?api_key=" DEVICE_API_KEY
