// DTMS firmware tests.
//
// Builds the real Dtms.ino (with its headers) against host stubs and a fake
// SIMCom A7677S modem, then runs one named scenario per process so every test
// starts from a fresh boot. Time is virtual (see stubs/Arduino.h), so ten
// minutes of firmware time run in seconds.
//
// Run all tests with tests/dtms/run.sh. Run one with:
//   ./dtms_tests <test-name>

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

// ============================================================================
// Fake A7677S modem
// ============================================================================

struct FakeModem
{
  // Server-side state
  std::vector<uint8_t> image;          // firmware served by the download route
  std::string imageVersion = "9.9.9";
  bool offerUpdate = false;            // /api/iot/firmware/check offers `image`
  std::deque<std::string> commands;    // queued command JSON for the poll route

  // Modem power-on behaviour. Until `readyAtS` (simulated seconds since power
  // on) the modem ignores everything. After that it only understands commands
  // sent at `modemBaud`; at any other rate it sees garbage and stays silent.
  double readyAtS = 0;
  unsigned long modemBaud = 921600;
  int atCount = 0;                     // AT commands the modem answered

  // Link behaviour
  unsigned long latencyMs = 3000;      // AT+HTTPACTION round trip
  bool reportZeroLength = false;       // "+HTTPACTION: m,200,0" for small bodies
  bool omitTerminator = false;         // no "+HTTPREAD: 0" after small bodies

  // Fault injection for the OTA stream: decide per AT+HTTPREAD whether to drop
  // `len` bytes at offset `at` of the byte stream sent to the ESP32.
  std::function<bool(int readIndex, size_t chunkStart, size_t &at, size_t &len)> fault;

  // Observations
  std::vector<double> dataStarts, pollStarts, heartbeatStarts;
  std::vector<std::string> commandResults;   // bodies POSTed to /result
  std::vector<std::string> firmwareStatuses; // bodies POSTed to /firmware/status
  int otaReads = 0;

  // Per-request state
  std::string url;
  std::vector<uint8_t> body;           // body of the last HTTPACTION
  size_t lastStart = 0;
  std::map<size_t, int> readsPerChunk;
  bool awaitingPayload = false;

  static size_t param(const std::string &u, const char *key)
  {
    size_t p = u.find(key);
    return p == std::string::npos ? 0 : (size_t)strtoul(u.c_str() + p + strlen(key), nullptr, 10);
  }

  bool urlHas(const char *s) const { return url.find(s) != std::string::npos; }

  static std::string sha256Hex(const std::vector<uint8_t> &d)
  {
    unsigned char h[32];
    SHA256(d.data(), d.size(), h);
    char hex[65];
    for (int i = 0; i < 32; i++) snprintf(hex + 2 * i, 3, "%02x", h[i]);
    return std::string(hex, 64);
  }

  void setBody(const std::string &s) { body.assign(s.begin(), s.end()); }

  void handle(HardwareSerial &s, const std::string &cmd)
  {
    const double t = g_vt_us / 1e6;

    if (t < readyAtS || s.baud != modemBaud) return;   // still booting, or wrong baud
    atCount++;

    // A7677S: AT+IPREX changes (and saves) the baud rate after replying OK.
    if (cmd.rfind("AT+IPREX=", 0) == 0)
    {
      s.queue("OK\r\n", 5);
      modemBaud = strtoul(cmd.c_str() + 9, nullptr, 10);
      return;
    }

    // The line after AT+HTTPDATA is the POST payload.
    if (awaitingPayload)
    {
      awaitingPayload = false;
      if (urlHas("/result")) commandResults.push_back(cmd);
      else if (urlHas("/api/iot/firmware/status")) firmwareStatuses.push_back(cmd);
      s.queue("OK\r\n", 5);
      return;
    }

    if (cmd.rfind("AT+HTTPPARA=\"URL\",\"", 0) == 0)
    {
      url = cmd.substr(19, cmd.size() - 20);
      s.queue("OK\r\n", 5);
    }
    else if (cmd == "AT+CPIN?")  s.queue("+CPIN: READY\r\n\r\nOK\r\n", 5);
    else if (cmd == "AT+CREG?")  s.queue("+CREG: 0,1\r\n\r\nOK\r\n", 5);
    else if (cmd == "AT+CGACT?") s.queue("+CGACT: 1,1\r\n\r\nOK\r\n", 5);
    else if (cmd == "AT+CSQ")    s.queue("+CSQ: 20,99\r\n\r\nOK\r\n", 5);
    else if (cmd.rfind("AT+HTTPDATA=", 0) == 0)
    {
      awaitingPayload = true;
      s.queue("DOWNLOAD\r\n", 5);
    }
    else if (cmd.rfind("AT+HTTPACTION=", 0) == 0) action(s, cmd == "AT+HTTPACTION=1", t);
    else if (cmd.rfind("AT+HTTPREAD=0,", 0) == 0) readSmallBody(s);
    else if (cmd.rfind("AT+HTTPREAD=", 0) == 0)   readFramedBody(s);
    else s.queue("OK\r\n", 5);   // AT, ATE0, HTTPINIT/TERM, CSSLCFG, other HTTPPARA
  }

  void action(HardwareSerial &s, bool post, double t)
  {
    bool download = false;

    if (urlHas("/api/iot/firmware/download/"))
    {
      size_t start = param(url, "start="), end = param(url, "end=");
      if (end == 0 || end > image.size()) end = image.size();
      lastStart = start;
      body.assign(image.begin() + start, image.begin() + end);
      download = true;
    }
    else if (urlHas("/api/iot/firmware/check"))
    {
      if (offerUpdate)
        setBody("{\"update_available\":true,\"firmware_url\":\"https://srv/api/iot/firmware/download/"
                + imageVersion + "?token=t\",\"version\":\"" + imageVersion + "\",\"size\":"
                + std::to_string(image.size()) + ",\"sha256\":\"" + sha256Hex(image) + "\"}");
      else
        setBody("{\"update_available\":false}");
    }
    else if (urlHas("/api/data"))
    {
      dataStarts.push_back(t);
      setBody("{\"received\":true}");
    }
    else if (urlHas("/api/commands/") && !urlHas("/result"))
    {
      pollStarts.push_back(t);
      if (commands.empty()) setBody("{\"command\":null}");
      else { setBody(commands.front()); commands.pop_front(); }
    }
    else
    {
      if (urlHas("/api/heartbeat")) heartbeatStarts.push_back(t);
      setBody("{\"received\":true}");
    }

    long reported = (reportZeroLength && !download) ? 0 : (long)body.size();
    s.queue("OK\r\n", 5);
    s.queue(std::string("\r\n+HTTPACTION: ") + (post ? "1" : "0") + "," + (download ? "206" : "200")
            + "," + std::to_string(reported) + "\r\n", download ? 50 : latencyMs);
  }

  void readSmallBody(HardwareSerial &s)
  {
    std::string b(body.begin(), body.end());
    std::string out = "\r\nOK\r\n\r\n+HTTPREAD: " + std::to_string(b.size()) + "\r\n" + b + "\r\n";
    if (!omitTerminator) out += "+HTTPREAD: 0\r\n";
    s.queue(out, 20);
  }

  // The exact stream the modem sends for AT+HTTPREAD=<len>: 1024-byte
  // segments, each with a header and a separator, then a terminator.
  void readFramedBody(HardwareSerial &s)
  {
    std::vector<uint8_t> out;
    auto put = [&](const std::string &x) { out.insert(out.end(), x.begin(), x.end()); };
    put("\r\nOK\r\n\r\n");
    for (size_t off = 0; off < body.size(); off += 1024)
    {
      size_t n = (body.size() - off < 1024) ? body.size() - off : 1024;
      put("+HTTPREAD: " + std::to_string(n) + "\r\n");
      out.insert(out.end(), body.begin() + off, body.begin() + off + n);
      put("\r\n");
    }
    put("+HTTPREAD: 0\r\n");

    int idx = readsPerChunk[lastStart]++;
    size_t at = 0, len = 0;
    if (fault && fault(idx, lastStart, at, len) && at < out.size())
    {
      if (len > out.size() - at) len = out.size() - at;
      out.erase(out.begin() + at, out.begin() + at + len);
    }
    otaReads++;
    s.queue(out.data(), out.size(), 20);
  }
};

FakeModem modem;

// ============================================================================
// Helpers
// ============================================================================

static int g_failures = 0;

static void check(bool ok, const std::string &what)
{
  printf("    [%s] %s\n", ok ? "PASS" : "FAIL", what.c_str());
  if (!ok) g_failures++;
}

struct GapStats { size_t count = 0; double avg = 0, min = 0, max = 0; };

static GapStats gaps(const std::vector<double> &starts, double from)
{
  GapStats g;
  std::vector<double> v;
  for (size_t i = 1; i < starts.size(); i++)
    if (starts[i - 1] >= from) v.push_back(starts[i] - starts[i - 1]);
  g.count = v.size();
  if (v.empty()) return g;
  g.min = 1e9;
  double sum = 0;
  for (double x : v) { sum += x; if (x < g.min) g.min = x; if (x > g.max) g.max = x; }
  g.avg = sum / v.size();
  return g;
}

static std::vector<uint8_t> makeImage(size_t size, uint32_t seed)
{
  std::mt19937 rng(seed);
  std::vector<uint8_t> img(size);
  for (auto &b : img) b = (uint8_t)rng();
  img[0] = 0xE9;   // ESP32 image magic
  return img;
}

static void boot()
{
  Serial.quiet = true;
  SerialGSM.onCommand = [](HardwareSerial &s, const std::string &c) { modem.handle(s, c); };
  setup();
}

static void runFor(double seconds)
{
  const uint64_t end = g_vt_us + (uint64_t)(seconds * 1e6);
  while (g_vt_us < end) loop();
}

static bool runOta(const std::vector<uint8_t> &image)
{
  modem.image = image;
  return performOTA(String("https://srv/api/iot/firmware/download/9.9.9?token=t"), String("9.9.9"),
                    image.size(), String(FakeModem::sha256Hex(image).c_str()));
}

// Drops `len` bytes at stream offset `at` on the first read of one chunk.
static void dropOnce(size_t chunkStart, size_t at, size_t len)
{
  modem.fault = [=](int idx, size_t start, size_t &a, size_t &l) {
    if (idx != 0 || start != chunkStart) return false;
    a = at; l = len;
    return true;
  };
}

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
