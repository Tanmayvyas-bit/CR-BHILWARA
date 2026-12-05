// Shared test support: fake A7677S modem and helpers.
//
// Include AFTER the sketch (it uses OTA_DEVICE_MARKER and the sketch's
// setup()/loop()/SerialGSM).
#pragma once
#include <cstdint>
#include <random>
#include <openssl/sha.h>

// ============================================================================
// Fake A7677S modem
// ============================================================================

struct FakeModem
{
  // Server-side state
  std::vector<uint8_t> image;          // firmware served by the download route
  std::string imageVersion = "9.9.9";
  bool offerUpdate = false;            // /api/iot/firmware/check offers `image`
  bool inlineOtaOffer = false;         // next /api/data reply carries an OTA offer for `image`
  int fwChecks = 0;                    // requests to /api/iot/firmware/check
  std::deque<std::string> commands;    // queued command JSON for the poll route
  std::string devicePhaseReply = "{\"phase\":\"NONE\",\"switch_delay\":3000}";   // GET /api/device/phase
  std::vector<std::string> dataBodies; // telemetry payloads POSTed to /api/data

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
  std::vector<std::string> commandResultUrls;   // matching URLs (contain the command id)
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
      if (urlHas("/result")) { commandResults.push_back(cmd); commandResultUrls.push_back(url); }
      else if (urlHas("/api/iot/firmware/status")) firmwareStatuses.push_back(cmd);
      else if (urlHas("/api/data")) dataBodies.push_back(cmd);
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
      fwChecks++;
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
      if (inlineOtaOffer)
      {
        // The server hands a pending OTA command to the next telemetry POST.
        inlineOtaOffer = false;
        setBody("{\"received\":true,\"firmware_url\":\"https://srv/api/iot/firmware/download/"
                + imageVersion + "?token=t\",\"version\":\"" + imageVersion + "\",\"size\":"
                + std::to_string(image.size()) + ",\"sha256\":\"" + sha256Hex(image) + "\"}");
      }
      else
      {
        setBody("{\"received\":true}");
      }
    }
    else if (urlHas("/api/device/phase"))
    {
      setBody(devicePhaseReply);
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

// Random image with the ESP32 magic byte and a device-type marker. By default
// the marker is this sketch's own, so OTA accepts the image; pass another
// marker (or nullptr for none) to test the device-type guard.
static std::vector<uint8_t> makeImage(size_t size, uint32_t seed,
                                      const char *marker = OTA_DEVICE_MARKER,
                                      size_t markerAt = 70000)
{
  std::mt19937 rng(seed);
  std::vector<uint8_t> img(size);
  for (auto &b : img) b = (uint8_t)rng();
  img[0] = 0xE9;   // ESP32 image magic
  if (marker)
    memcpy(img.data() + markerAt, marker, strlen(marker));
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
