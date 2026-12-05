#pragma once

#include <Arduino.h>
#include <Update.h>
#include <Preferences.h>
#include <mbedtls/md.h>
#include "simcom_gsm.h"
#include "device_id.h"

// SHARED FILE: an identical copy lives in Dtms/ and swapper/. See the note at
// the top of simcom_gsm.h.

extern bool otaInProgress;
extern String otaStatus;

// ==================== Device-type guard ====================
// The backend stores DTMS and swapper builds in one list and picks updates
// only by channel and version, so it can offer a board the other board's
// firmware. On the swapper that would be dangerous: DTMS firmware drives
// GPIO 16 and 17 as a UART, and those pins are the swapper's R and Y relays.
//
// Every build therefore carries this marker (it is the search pattern
// below, so it is always present in the image), and an update is installed
// only if the downloaded image contains the marker for this board's type.
// Builds made before this guard existed have no marker and are refused.

#ifndef FW_DEVICE_TYPE
#error "Define FW_DEVICE_TYPE (\"DTMS\" or \"SWAPPER\") in firmware.h"
#endif

static const char OTA_DEVICE_MARKER[] __attribute__((used)) = "CRZ-FW-DEVICE:" FW_DEVICE_TYPE ";";
static const size_t OTA_DEVICE_MARKER_LEN = sizeof(OTA_DEVICE_MARKER) - 1;

// Looks for OTA_DEVICE_MARKER in a stream of chunks, including a marker that
// straddles two chunks.
struct DeviceMarkerScan
{
  uint8_t tail[sizeof(OTA_DEVICE_MARKER)];   // last bytes of the previous chunk
  size_t tailLen = 0;
  bool found = false;

  static bool matchAt(const uint8_t *p)
  {
    return memcmp(p, OTA_DEVICE_MARKER, OTA_DEVICE_MARKER_LEN) == 0;
  }

  void feed(const uint8_t *data, size_t len)
  {
    if (found || len == 0) return;
    const size_t m = OTA_DEVICE_MARKER_LEN;

    // Matches that start in the previous chunk's tail.
    if (tailLen > 0)
    {
      uint8_t joined[2 * sizeof(OTA_DEVICE_MARKER)];
      size_t take = (len < m - 1) ? len : m - 1;
      memcpy(joined, tail, tailLen);
      memcpy(joined + tailLen, data, take);
      for (size_t i = 0; i + m <= tailLen + take; i++)
        if (matchAt(joined + i)) { found = true; return; }
    }

    for (size_t i = 0; i + m <= len; i++)
      if (data[i] == (uint8_t)OTA_DEVICE_MARKER[0] && matchAt(data + i)) { found = true; return; }

    // Keep the last m-1 bytes (fewer if the chunk is short).
    if (len >= m - 1)
    {
      memcpy(tail, data + len - (m - 1), m - 1);
      tailLen = m - 1;
    }
    else
    {
      size_t keep = (tailLen + len > m - 1) ? m - 1 - len : tailLen;
      memmove(tail, tail + tailLen - keep, keep);
      memcpy(tail + keep, data, len);
      tailLen = keep + len;
    }
  }
};

#ifndef OTA_REBOOT_DELAY_MS
#define OTA_REBOOT_DELAY_MS 3000
#endif

// Bytes requested per ranged HTTP GET, and the size of the RAM buffer each
// chunk is collected in before it touches flash. If the heap cannot supply a
// buffer this large, performOTAAttempt() halves it down to 4 KB.
#ifndef OTA_CHUNK_BYTES
#define OTA_CHUNK_BYTES 32768
#endif

// Times a single chunk is re-fetched before the attempt is abandoned.
#ifndef OTA_MAX_CHUNK_RETRIES
#define OTA_MAX_CHUNK_RETRIES 5
#endif

// No-byte timeout while AT+HTTPREAD is streaming. The modem already holds the
// whole chunk in its own memory at that point and sends it at UART speed, so
// a healthy 32 KB chunk arrives in well under a second. Ten seconds of
// silence can only mean bytes were lost.
#ifndef OTA_STALL_TIMEOUT_MS
#define OTA_STALL_TIMEOUT_MS 10000UL
#endif

// Full download attempts before reporting failure. With per-chunk checks,
// a corrupt chunk is re-fetched instead of flashed, so this outer retry
// should rarely be needed.
#ifndef OTA_MAX_FULL_ATTEMPTS
#define OTA_MAX_FULL_ATTEMPTS 3
#endif

// Overall budget for one download attempt. The backend signs the download URL
// with a one-hour JWT, so continuing past this point can only fail on an
// expired token.
#ifndef OTA_TOTAL_TIMEOUT_MS
#define OTA_TOTAL_TIMEOUT_MS 2700000UL   // 45 min
#endif

inline void setupOTA()
{
  otaInProgress = false;
  otaStatus = "";
}

// ==================== Streaming SHA-256 ====================
// The generic mbedtls_md_* API is used instead of mbedtls_sha256_*: its symbol
// names are identical across the mbedTLS 2.x and 3.x builds shipped by
// different ESP32 Arduino cores, whereas mbedtls_sha256_starts() was renamed
// between those versions.

struct Sha256Stream
{
  mbedtls_md_context_t ctx;
  bool active = false;

  bool begin()
  {
    const mbedtls_md_info_t *info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    if (info == nullptr) return false;

    mbedtls_md_init(&ctx);
    if (mbedtls_md_setup(&ctx, info, 0) != 0) { mbedtls_md_free(&ctx); return false; }
    if (mbedtls_md_starts(&ctx) != 0)         { mbedtls_md_free(&ctx); return false; }

    active = true;
    return true;
  }

  void update(const uint8_t *data, size_t len)
  {
    if (active) mbedtls_md_update(&ctx, data, len);
  }

  String finishHex()
  {
    if (!active) return "";

    uint8_t digest[32];
    int rc = mbedtls_md_finish(&ctx, digest);
    mbedtls_md_free(&ctx);
    active = false;
    if (rc != 0) return "";

    char hex[65];
    for (int i = 0; i < 32; i++)
      snprintf(hex + (i * 2), 3, "%02x", digest[i]);
    hex[64] = '\0';
    return String(hex);
  }

  void cancel()
  {
    if (active) { mbedtls_md_free(&ctx); active = false; }
  }

  ~Sha256Stream() { cancel(); }
};

// SHA-256 of the last image installed over the air, kept in NVS. Used by
// checkForOTAUpdate() to avoid reinstalling the same image forever.
inline String lastInstalledSha()
{
  Preferences p;
  if (!p.begin("dtms-ota", true)) return "";   // namespace not created yet
  String sha = p.getString("sha", "");
  p.end();
  return sha;
}

inline void rememberInstalledSha(const String &sha)
{
  Preferences p;
  if (!p.begin("dtms-ota", false)) return;
  p.putString("sha", sha);
  p.end();
}

// SHA-256 of the last image refused as built for another board type, so the
// automatic check does not download it again and again.
inline String lastRejectedSha()
{
  Preferences p;
  if (!p.begin("dtms-ota", true)) return "";
  String sha = p.getString("rejsha", "");
  p.end();
  return sha;
}

inline void rememberRejectedSha(const String &sha)
{
  Preferences p;
  if (!p.begin("dtms-ota", false)) return;
  p.putString("rejsha", sha);
  p.end();
}

// Owns the chunk buffer so every return path frees it.
struct ChunkBuffer
{
  uint8_t *data = nullptr;
  size_t capacity = 0;

  // Tries `preferred` bytes, halving down to 4 KB if the heap is fragmented.
  bool allocate(size_t preferred)
  {
    for (size_t size = preferred; size >= 4096; size /= 2)
    {
      data = (uint8_t *)malloc(size);
      if (data) { capacity = size; return true; }
    }
    return false;
  }

  ~ChunkBuffer() { free(data); }
};

// ==================== Firmware Download ====================
// Why chunks go through RAM first:
//
// Writing to flash while the modem streams AT+HTTPREAD loses bytes. A flash
// erase or write disables the ESP32's instruction cache, which also stops the
// UART interrupt from running, and the UART's 128-byte hardware FIFO
// overflows within about 1.4 ms at 921600 baud. The callback was also slower
// than the line (flash, SHA and serial printing), so the 16 KB RX buffer
// could fill up on top of that.
//
// The fix is to keep the streaming phase to a plain memcpy: collect the whole
// chunk in RAM, check that its length and framing are intact, and only then
// hash it and write it to flash, while the modem is idle. A chunk that fails
// the check is discarded and re-fetched from the same offset. Nothing
// unverified ever reaches flash, so one bad chunk cannot corrupt the image.

inline String otaRangeUrl(const String &base, size_t start, size_t end)
{
  String url = base;
  url += (base.indexOf('?') >= 0) ? '&' : '?';
  url += "start=";
  url += String((unsigned long)start);
  url += "&end=";
  url += String((unsigned long)end);
  return url;
}

// One download+verify attempt, starting from a clean Update.begin(). Returns
// true when a verified image is staged. On failure, fills in failReasonOut
// and leaves nothing open (Update.abort() has run). wrongDeviceOut is set
// when the image is intact but built for another board type; retrying
// cannot help then.
inline bool performOTAAttempt(const String &fwUrl, const String &version,
                              size_t totalSize, const String &expectedSha256,
                              String &failReasonOut, bool &wrongDeviceOut)
{
  wrongDeviceOut = false;
  DeviceMarkerScan marker;

  ChunkBuffer chunk;
  if (!chunk.allocate(OTA_CHUNK_BYTES))
  {
    failReasonOut = "no RAM for chunk buffer (free heap " + String((unsigned)ESP.getFreeHeap()) + ")";
    Serial.println("[OTA] " + failReasonOut);
    return false;
  }
  Serial.printf("[OTA] Chunk buffer: %u bytes\n", (unsigned)chunk.capacity);

  if (!Update.begin(totalSize, U_FLASH))
  {
    Serial.printf("[OTA] Update.begin failed (err %d)\n", Update.getError());
    failReasonOut = "No OTA partition for " + String((unsigned)totalSize) + " bytes";
    return false;
  }

  Sha256Stream sha;
  if (!sha.begin())
  {
    Serial.println("[OTA] SHA-256 context unavailable -- aborting rather than flashing unverified");
    Update.abort();
    failReasonOut = "sha256 context unavailable";
    return false;
  }

  if (!httpSetupSession())
  {
    Update.abort();
    failReasonOut = "could not open HTTP session";
    return false;
  }

  const unsigned long startedAt = millis();
  size_t written = 0;
  int retries = 0;
  int totalRefetches = 0;

  while (written < totalSize)
  {
    // The whole download takes minutes; each chunk is well within the
    // watchdog timeout.
    watchdogFeed();

    if (millis() - startedAt > OTA_TOTAL_TIMEOUT_MS)
    {
      failReasonOut = "timed out at " + String((unsigned long)written) + "/" + String((unsigned long)totalSize);
      Update.abort();
      return false;
    }

    const size_t remaining = totalSize - written;
    const size_t want = (remaining < chunk.capacity) ? remaining : chunk.capacity;

    // Streaming phase: copy into RAM only. No flash writes, no printing.
    size_t filled = 0;
    size_t received = 0;
    long declared = 0;
    RangeReadStatus st = gsmHttpReadRange(
      otaRangeUrl(fwUrl, written, written + want),
      [&](uint8_t *data, size_t len, size_t, size_t) -> bool
      {
        if (filled + len > want) return false;   // server sent more than asked
        memcpy(chunk.data + filled, data, len);
        filled += len;
        return true;
      },
      received, declared, 120000, OTA_STALL_TIMEOUT_MS);

    bool chunkOk = (st == RangeReadStatus::Ok)
                && declared == (long)want
                && filled == want;

    if (!chunkOk)
    {
      totalRefetches++;
      if (++retries > OTA_MAX_CHUNK_RETRIES)
      {
        failReasonOut = "chunk at " + String((unsigned long)written) + " failed "
                      + String(OTA_MAX_CHUNK_RETRIES) + " times (" + rangeReadStatusName(st) + ")";
        Update.abort();
        return false;
      }

      Serial.printf("[OTA] Chunk at %u rejected (%s, got %u/%u, server declared %ld) -- re-fetching (%d/%d)\n",
                    (unsigned)written, rangeReadStatusName(st), (unsigned)filled, (unsigned)want,
                    declared, retries, OTA_MAX_CHUNK_RETRIES);

      // The modem may still hold part of the abandoned response, so start
      // the retry on a fresh session.
      delay(500UL * retries);
      if (!httpSetupSession())
      {
        failReasonOut = "could not rebuild HTTP session";
        Update.abort();
        return false;
      }
      continue;
    }

    // Commit phase: the modem is idle now, so flash work cannot lose bytes.
    sha.update(chunk.data, want);
    marker.feed(chunk.data, want);
    if (Update.write(chunk.data, want) != want)
    {
      failReasonOut = "flash write failed at " + String((unsigned long)written)
                    + " (err " + String(Update.getError()) + ")";
      Update.abort();
      return false;
    }

    written += want;
    retries = 0;

    int pct = (int)((written * 100UL) / totalSize);
    otaStatus = String(pct) + "%";
    Serial.printf("[OTA] %d%% (%u/%u KB)\n", pct,
                  (unsigned)(written / 1024), (unsigned)(totalSize / 1024));
  }

  Serial.printf("[OTA] Download complete in %lu s, %d chunk re-fetch(es)\n",
                (millis() - startedAt) / 1000UL, totalRefetches);

  // ---- Verify before committing ----
  String actual = sha.finishHex();
  String expect = expectedSha256;
  expect.toLowerCase();

  if (actual.length() != 64 || actual != expect)
  {
    Serial.println("[OTA] DIGEST MISMATCH -- refusing to boot this image");
    Serial.println("[OTA]   expected: " + expect);
    Serial.println("[OTA]   actual  : " + actual);
    failReasonOut = "sha256 mismatch";
    Update.abort();
    return false;
  }
  Serial.println("[OTA] SHA-256 verified");

  if (!marker.found)
  {
    Serial.println("[OTA] REFUSED: this image is not a " FW_DEVICE_TYPE " build "
                   "(it is for another board type, or predates the device-type check)");
    failReasonOut = "not a " FW_DEVICE_TYPE " firmware image";
    wrongDeviceOut = true;
    Update.abort();
    return false;
  }

  if (Update.hasError() || !Update.end())
  {
    failReasonOut = "finalize failed (err " + String(Update.getError()) + ")";
    Serial.println("[OTA] " + failReasonOut);
    Update.abort();
    return false;
  }

  Serial.println("[OTA] Image flashed and ready to boot v" + version);
  return true;
}

// Downloads, flashes and verifies a firmware image, retrying the whole
// download up to OTA_MAX_FULL_ATTEMPTS times.
//
// Returns true when a verified image is staged in the inactive OTA
// partition. The caller is responsible for rebooting, so the command
// acknowledgement round trip can complete first.
//
// expectedSha256 is mandatory: an unverified image is refused.
inline bool performOTA(const String &fwUrl, const String &version,
                       size_t totalSize, const String &expectedSha256)
{
  if (otaInProgress)
  {
    Serial.println("[OTA] Already in progress -- request ignored");
    return false;
  }

  if (!gsmReady)
  {
    Serial.println("[OTA] GSM not ready");
    reportFirmwareStatus("failed", "GSM not ready");
    return false;
  }

  if (totalSize == 0)
  {
    Serial.println("[OTA] Refusing update with unknown image size");
    reportFirmwareStatus("failed", "Unknown image size");
    return false;
  }

  // The backend's Firmware schema makes sha256 mandatory, so a missing digest
  // means something is wrong. Never flash without one.
  if (expectedSha256.length() != 64)
  {
    Serial.println("[OTA] Refusing update: no usable sha256 digest supplied");
    reportFirmwareStatus("failed", "no sha256 digest -- refused");
    return false;
  }

  otaInProgress = true;
  otaStatus = "Starting";

  String failReason;
  for (int attempt = 1; attempt <= OTA_MAX_FULL_ATTEMPTS; attempt++)
  {
    Serial.printf("[OTA] Target v%s, %u bytes (%u KB) -- attempt %d/%d\n",
                  version.c_str(), (unsigned)totalSize, (unsigned)(totalSize / 1024),
                  attempt, OTA_MAX_FULL_ATTEMPTS);
    reportFirmwareStatus("downloading", version + (attempt > 1 ? " (retry " + String(attempt) + ")" : ""));

    failReason = "";
    bool wrongDevice = false;
    String sha = expectedSha256;
    sha.toLowerCase();

    if (performOTAAttempt(fwUrl, version, totalSize, expectedSha256, failReason, wrongDevice))
    {
      rememberInstalledSha(sha);

      otaStatus = "Completed";
      reportFirmwareStatus("success", version);
      otaInProgress = false;
      return true;
    }

    Serial.println("[OTA] Attempt failed: " + failReason);

    if (wrongDevice)
    {
      rememberRejectedSha(sha);
      otaStatus = "Refused: " + failReason;
      reportFirmwareStatus("failed", failReason);
      otaInProgress = false;
      return false;
    }
    if (attempt < OTA_MAX_FULL_ATTEMPTS)
    {
      Serial.printf("[OTA] Retrying from scratch (%d/%d)...\n", attempt + 1, OTA_MAX_FULL_ATTEMPTS);
      delay(2000);
    }
  }

  Serial.println("[OTA] FAILED after " + String(OTA_MAX_FULL_ATTEMPTS) + " attempts: " + failReason);
  otaStatus = "Failed: " + failReason;
  reportFirmwareStatus("failed", failReason + " (after " + String(OTA_MAX_FULL_ATTEMPTS) + " attempts)");
  otaInProgress = false;
  return false;
}

// Asks the backend whether a newer build exists and installs it if so.
// Returns true when a verified image is staged (caller should reboot).
//
// The server decides "newer" by comparing version labels. If a build was
// uploaded with a label higher than the FW_VERSION compiled into it, every
// board would install it, reboot, still report the lower version, and
// install it again on the next check, forever. To stop that, this check
// skips an image whose SHA-256 matches the last image installed over the
// air. Commands pushed from the website bypass this check, so a deliberate
// reinstall still works.
inline bool checkForOTAUpdate()
{
  if (otaInProgress || !gsmReady) return false;

  String url, version, sha256;
  size_t size = 0;

  if (!checkOTAUpdate(url, version, size, sha256))
    return false;

  String sha = sha256;
  sha.toLowerCase();
  if (sha.length() == 64 && sha == lastInstalledSha())
  {
    Serial.println("[OTA] Server offers v" + version + ", but that exact image is already installed "
                   "(it reports v" FW_VERSION "). Its FW_VERSION was not raised before upload -- skipping.");
    return false;
  }

  if (sha.length() == 64 && sha == lastRejectedSha())
  {
    Serial.println("[OTA] Server offers v" + version + ", already refused as not a "
                   FW_DEVICE_TYPE " build -- skipping.");
    return false;
  }

  Serial.println("[OTA] Update available: v" + version);
  return performOTA(url, version, size, sha256);
}
