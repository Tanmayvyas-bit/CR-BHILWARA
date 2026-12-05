// Task watchdog stand-in. Records the virtual time of every feed so tests can
// check the longest gap the firmware ever leaves between feeds.
#pragma once
#include <cstdint>

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_ERR_INVALID_ARG 0x102
#define ESP_ERR_INVALID_STATE 0x103

extern uint64_t g_vt_us;

struct WdtStats
{
  bool initialised = false;
  bool subscribed = false;
  uint32_t timeoutS = 0;
  uint64_t lastFeedUs = 0;
  uint64_t maxGapUs = 0;
  long feeds = 0;

  void reset() { *this = WdtStats(); }
};
inline WdtStats &wdtStats() { static WdtStats s; return s; }

inline esp_err_t esp_task_wdt_init(uint32_t timeoutS, bool)
{
  wdtStats().initialised = true;
  wdtStats().timeoutS = timeoutS;
  return ESP_OK;
}

inline esp_err_t esp_task_wdt_add(void *)
{
  WdtStats &w = wdtStats();
  w.subscribed = true;
  w.lastFeedUs = g_vt_us;
  return ESP_OK;
}

inline esp_err_t esp_task_wdt_reset()
{
  WdtStats &w = wdtStats();
  if (!w.subscribed) return ESP_OK;
  uint64_t gap = g_vt_us - w.lastFeedUs;
  if (gap > w.maxGapUs) w.maxGapUs = gap;
  w.lastFeedUs = g_vt_us;
  w.feeds++;
  return ESP_OK;
}
