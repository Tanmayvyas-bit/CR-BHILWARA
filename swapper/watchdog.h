#pragma once

// Task watchdog for the Arduino loop task.
//
// If the loop task stops making progress for WATCHDOG_TIMEOUT_S, the ESP32
// panics and reboots, and the next heartbeat reports restart_reason
// "task_wdt". This covers hangs that no timeout in our own code can catch,
// such as a library call that never returns.
//
// The firmware's own waits all have timeouts, and the long ones (modem
// bring-up, HTTP actions, OTA chunks) call watchdogFeed() while they wait,
// so the longest gap between feeds in normal operation is well under a
// minute. The timeout leaves a wide margin over that.

#include <Arduino.h>
#include <esp_task_wdt.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

#ifndef WATCHDOG_TIMEOUT_S
#define WATCHDOG_TIMEOUT_S 120
#endif

inline bool &watchdogArmed()
{
  static bool armed = false;
  return armed;
}

// Arms the watchdog for the calling task (call it from setup()).
inline bool watchdogBegin(uint32_t timeoutS = WATCHDOG_TIMEOUT_S)
{
  esp_err_t err;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  // Arduino core 3.x and later (ESP-IDF 5). The core has usually started the
  // watchdog already, so reconfigure it, and only initialise it if not.
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = timeoutS * 1000;
  // Keep watching the core 0 idle task, as the core's default does. Core 1
  // runs this sketch's loop, which busy-waits on the modem, so its idle task
  // must not be watched.
  cfg.idle_core_mask = (portNUM_PROCESSORS > 1) ? (1 << 0) : 0;
  cfg.trigger_panic = true;
  err = esp_task_wdt_reconfigure(&cfg);
  if (err == ESP_ERR_INVALID_STATE)
    err = esp_task_wdt_init(&cfg);
#else
  // Arduino core 2.x (ESP-IDF 4): init also reconfigures a running watchdog.
  err = esp_task_wdt_init(timeoutS, true);
#endif

  if (err != ESP_OK)
  {
    Serial.printf("[WDT] Could not configure watchdog (err %d) -- running without it\n", (int)err);
    return false;
  }

  err = esp_task_wdt_add(NULL);
  if (err != ESP_OK && err != ESP_ERR_INVALID_ARG)   // INVALID_ARG: already subscribed
  {
    Serial.printf("[WDT] Could not watch the loop task (err %d) -- running without it\n", (int)err);
    return false;
  }

  watchdogArmed() = true;
  Serial.printf("[WDT] Watchdog armed: reboot if the loop stalls for %u s\n", (unsigned)timeoutS);
  return true;
}

// Tells the watchdog the loop task is still alive. Safe to call any time,
// including before watchdogBegin() or if arming failed.
inline void watchdogFeed()
{
  if (watchdogArmed()) esp_task_wdt_reset();
}
