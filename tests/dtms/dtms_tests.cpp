// DTMS firmware tests.
//
// Builds the real Dtms.ino (with its headers) against host stubs and a fake
// SIMCom A7677S modem, then runs one named scenario per process so every test
// starts from a fresh boot. Time is virtual (see stubs/Arduino.h), so ten
// minutes of firmware time run in seconds.
//
// Run all tests with tests/run.sh. Run one with:
//   tests/build/dtms_tests <test-name>

#include <cstdint>
#include <random>
#include <openssl/sha.h>

uint64_t g_vt_us = 0;

#include "Arduino.h"
#include "Update.h"
#include "esp_task_wdt.h"

HardwareSerial Serial(0);
EspClass ESP;
UpdateClass Update;

#include "Dtms.ino"

// Lets the suite build against older firmware (to confirm the tests catch
// known bugs). The watchdog test then fails, as it should.
#ifndef WATCHDOG_TIMEOUT_S
#define WATCHDOG_TIMEOUT_S 120
#endif

#include "test_support.h"


// ============================================================================
// Tests
// ============================================================================

static const size_t IMAGE_SIZE = 387792;   // size of the field build

// --- OTA ---------------------------------------------------------------------

static void test_ota_clean()
{
  boot();
  bool ok = runOta(makeImage(IMAGE_SIZE, 1));
  check(ok && Update.committed, "OTA succeeds on a clean link");
  check(Update.image == modem.image, "flashed image is byte-for-byte identical");
  check(modem.otaReads == 12, "one read per 32 KB chunk, no re-fetches (got "
                              + std::to_string(modem.otaReads) + ")");
}

// Field failure: every chunk lost ~4 KB on its first read.
static void test_ota_lost_kilobytes()
{
  boot();
  modem.fault = [](int idx, size_t, size_t &at, size_t &len) {
    if (idx != 0) return false;
    at = 20000; len = 4300;
    return true;
  };
  bool ok = runOta(makeImage(IMAGE_SIZE, 2));
  check(ok && Update.image == modem.image, "every chunk re-fetched once, image exact");
  check(Update.begins == 1, "caught per chunk, no whole-image retry");
}

// 1-3 lost bytes at positions that are hardest to detect.
static void test_ota_small_drops()
{
  // Per chunk: "\r\nOK\r\n\r\n" (8 bytes), then each 1024-byte segment adds
  // a 17-byte header and a 2-byte separator: 1043 bytes per segment.
  const size_t first = 8, seg = 1043;
  struct Case { const char *what; size_t at; };
  const Case cases[] = {
    { "mid-data",                 first + 17 + 500 },
    { "last byte of a segment",   first + 4 * seg + 17 + 1023 },
    { "\\r of a separator",       first + 7 * seg + 17 + 1024 },
    { "\\n of a separator",       first + 7 * seg + 17 + 1025 },
    { "inside a header",          first + 9 * seg + 5 },
    { "inside the length digits", first + 11 * seg + 12 },
    { "last byte of the chunk",   first + 31 * seg + 17 + 1023 },
  };
  boot();
  const std::vector<uint8_t> img = makeImage(IMAGE_SIZE, 3);
  for (size_t len = 1; len <= 3; len++)
    for (const Case &c : cases)
    {
      dropOnce(65536, c.at, len);
      modem.readsPerChunk.clear();
      Update.begins = 0;
      bool ok = runOta(img);
      check(ok && Update.image == img && Update.begins == 1,
            std::to_string(len) + " byte(s) lost at " + c.what + ": caught and re-fetched");
    }
}

static void test_ota_always_corrupt()
{
  boot();
  modem.fault = [](int, size_t start, size_t &at, size_t &len) {
    if (start != 131072) return false;
    at = 9000; len = 2000;
    return true;
  };
  bool ok = runOta(makeImage(IMAGE_SIZE, 4));
  check(!ok, "a chunk that is always corrupt makes OTA fail");
  check(!Update.committed && !Update.open, "nothing committed, update aborted");
  check(!otaInProgress, "otaInProgress cleared");
}

static void test_ota_requires_digest()
{
  boot();
  modem.image = makeImage(IMAGE_SIZE, 5);
  bool ok = performOTA(String("https://srv/api/iot/firmware/download/9.9.9?token=t"), String("9.9.9"),
                       modem.image.size(), String(""));
  check(!ok, "OTA without a SHA-256 is refused");
  check(Update.begins == 0, "flash never touched");
}

// The 6-hour check must not reinstall the image it is already running.
static void test_ota_no_reinstall_loop()
{
  boot();
  modem.image = makeImage(IMAGE_SIZE, 6);
  modem.offerUpdate = true;

  bool first = checkForOTAUpdate();
  check(first && Update.committed, "first offer is installed");

  int beginsBefore = Update.begins;
  bool second = checkForOTAUpdate();
  check(!second && Update.begins == beginsBefore,
        "same image offered again (mislabelled upload) is skipped");

  modem.image = makeImage(IMAGE_SIZE, 7);   // a genuinely new build
  bool third = checkForOTAUpdate();
  check(third && Update.image == modem.image, "a different image is still installed");
}

// The device-type guard: only images carrying this board's marker install.
static void test_ota_device_type_guard()
{
  boot();

  bool ok = runOta(makeImage(IMAGE_SIZE, 20, "CRZ-FW-DEVICE:SWAPPER;"));
  check(!ok && !Update.committed, "a swapper image is refused");
  check(Update.begins == 1, "refused after one download (no pointless retries)");

  Update.begins = 0;
  ok = runOta(makeImage(IMAGE_SIZE, 21, nullptr));
  check(!ok && !Update.committed, "an image without any marker (older build) is refused");

  // Marker split across the 32 KB chunk boundary at 65536.
  ok = runOta(makeImage(IMAGE_SIZE, 22, OTA_DEVICE_MARKER, 65536 - 7));
  check(ok && Update.committed, "a marker split across two chunks is still found");

  // Marker at the very end of the image.
  std::vector<uint8_t> img = makeImage(IMAGE_SIZE, 23, nullptr);
  memcpy(img.data() + img.size() - OTA_DEVICE_MARKER_LEN, OTA_DEVICE_MARKER, OTA_DEVICE_MARKER_LEN);
  ok = runOta(img);
  check(ok && Update.committed, "a marker in the last bytes of the image is found");
}

// The 6-hour check must not keep downloading an image it refused.
static void test_ota_rejected_not_redownloaded()
{
  boot();
  modem.image = makeImage(IMAGE_SIZE, 24, "CRZ-FW-DEVICE:SWAPPER;");
  modem.offerUpdate = true;

  check(!checkForOTAUpdate(), "swapper build offered on the check is refused");
  int readsAfterFirst = modem.otaReads;
  check(!checkForOTAUpdate(), "offered again: refused");
  check(modem.otaReads == readsAfterFirst, "and not downloaded a second time");
}

// --- Telemetry and scheduling -------------------------------------------------

static void cadenceRun(unsigned long latencyMs, double minutes)
{
  modem.latencyMs = latencyMs;
  boot();
  // Queue a command every so often so the poll path carries real work.
  for (int i = 0; i < 4; i++)
    modem.commands.push_back("{\"command\":{\"id\":\"c" + std::to_string(i)
                             + "\",\"type\":\"clear_logs\",\"params\":{}}}");
  runFor(minutes * 60);
}

static void test_telemetry_cadence()
{
  cadenceRun(3000, 10);
  GapStats t = gaps(modem.dataStarts, 30);
  printf("    telemetry gaps: avg %.1f s, min %.1f s, max %.1f s over %zu sends\n",
         t.avg, t.min, t.max, t.count);
  check(t.count > 50, "telemetry keeps running");
  check(t.avg > 9.7 && t.avg < 10.3, "telemetry averages 10 s");
  check(t.max < 16, "no telemetry gap longer than 16 s");
  check(modem.commandResults.size() == 4, "all 4 queued commands executed and acknowledged (got "
                                          + std::to_string(modem.commandResults.size()) + ")");
  check(gaps(modem.heartbeatStarts, 30).avg < 75, "heartbeats about every 60 s");
}

static void test_slow_network_not_starved()
{
  cadenceRun(12000, 10);
  GapStats p = gaps(modem.pollStarts, 30), h = gaps(modem.heartbeatStarts, 30);
  printf("    poll gap avg %.1f s, heartbeat gap avg %.1f s\n", p.avg, h.avg);
  check(p.count >= 5 && p.max < 90, "command polls keep running when POSTs exceed the interval");
  check(h.count >= 2 && h.max < 160, "heartbeats keep running when POSTs exceed the interval");
}

static void test_zero_length_replies()
{
  modem.reportZeroLength = true;
  cadenceRun(3000, 5);
  check(modem.commandResults.size() == 4, "commands arrive when the modem reports length 0");
}

static void test_no_terminator_replies()
{
  modem.reportZeroLength = true;
  modem.omitTerminator = true;
  cadenceRun(3000, 5);
  check(modem.commandResults.size() == 4, "commands arrive without a +HTTPREAD: 0 terminator");
  check(gaps(modem.dataStarts, 30).avg < 10.3, "telemetry still averages 10 s");
}

// --- Modem start-up -----------------------------------------------------------

// Power supply switched on: ESP32 and modem start together, and the modem
// needs ~18 s before it answers. (With a USB serial monitor, opening the port
// resets the ESP32 long after the modem has booted, which hid this.)
static void test_modem_slow_boot()
{
  modem.readyAtS = 18;
  boot();
  check(gsmReady, "modem found during start-up although it took 18 s to boot");
  runFor(60);
  check(modem.dataStarts.size() >= 4, "telemetry flowing within a minute ("
                                      + std::to_string(modem.dataStarts.size()) + " sends)");
}

// Modem slower than the start-up wait: the 30 s retries must still find it.
static void test_modem_found_by_retry()
{
  modem.readyAtS = 50;
  boot();
  check(!gsmReady, "start-up gives up while the modem is still off");
  runFor(120);
  check(gsmReady, "a later retry finds the modem at 921600 baud");
  check(!modem.dataStarts.empty(), "telemetry starts after the retry");
}

// Modem still at its factory 115200 baud: found, then switched to 921600.
static void test_modem_at_115200()
{
  modem.modemBaud = 115200;
  boot();
  check(gsmReady, "modem found at 115200 baud");
  check(modem.modemBaud == 921600 && SerialGSM.baud == 921600, "modem and ESP32 both moved to 921600");
  runFor(30);
  check(!modem.dataStarts.empty(), "telemetry works after the baud change");
}

// --- Watchdog -----------------------------------------------------------------

static void test_watchdog()
{
  modem.latencyMs = 12000;   // slowest network in these tests
  boot();
  check(wdtStats().subscribed && wdtStats().timeoutS == WATCHDOG_TIMEOUT_S,
        "watchdog armed for the loop task with a " + std::to_string(WATCHDOG_TIMEOUT_S) + " s timeout");

  runFor(10 * 60);

  // OTA with lost bytes on a slow link: the longest blocking operation.
  modem.fault = [](int idx, size_t, size_t &at, size_t &len) {
    if (idx != 0) return false;
    at = 20000; len = 4300;
    return true;
  };
  bool ok = runOta(makeImage(IMAGE_SIZE, 8));

  double maxGap = wdtStats().maxGapUs / 1e6;
  printf("    longest gap between watchdog feeds: %.1f s (%ld feeds)\n", maxGap, wdtStats().feeds);
  check(ok, "OTA still succeeds with the watchdog armed");
  check(maxGap < WATCHDOG_TIMEOUT_S / 2.0, "every feed gap is under half the timeout");
}

// ============================================================================

struct Test { const char *name; void (*fn)(); };

static const Test TESTS[] = {
  { "ota_clean",                test_ota_clean },
  { "ota_lost_kilobytes",       test_ota_lost_kilobytes },
  { "ota_small_drops",          test_ota_small_drops },
  { "ota_always_corrupt",       test_ota_always_corrupt },
  { "ota_requires_digest",      test_ota_requires_digest },
  { "ota_no_reinstall_loop",    test_ota_no_reinstall_loop },
  { "ota_device_type_guard",    test_ota_device_type_guard },
  { "ota_rejected_not_redownloaded", test_ota_rejected_not_redownloaded },
  { "telemetry_cadence",        test_telemetry_cadence },
  { "slow_network_not_starved", test_slow_network_not_starved },
  { "zero_length_replies",      test_zero_length_replies },
  { "no_terminator_replies",    test_no_terminator_replies },
  { "modem_slow_boot",          test_modem_slow_boot },
  { "modem_found_by_retry",     test_modem_found_by_retry },
  { "modem_at_115200",          test_modem_at_115200 },
  { "watchdog",                 test_watchdog },
};

int main(int argc, char **argv)
{
  setvbuf(stdout, nullptr, _IOLBF, 0);

  if (argc < 2 || !strcmp(argv[1], "--list"))
  {
    for (const Test &t : TESTS) printf("%s\n", t.name);
    return argc < 2 ? 2 : 0;
  }

  for (const Test &t : TESTS)
    if (!strcmp(argv[1], t.name))
    {
      t.fn();
      return g_failures ? 1 : 0;
    }

  fprintf(stderr, "unknown test: %s\n", argv[1]);
  return 2;
}
