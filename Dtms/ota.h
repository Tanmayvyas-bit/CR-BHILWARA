#pragma once

#include <Arduino.h>
#include <Update.h>
#include <mbedtls/md.h>
#include "simcom_gsm.h"
#include "device_id.h"

extern bool otaInProgress;
extern String otaStatus;

#ifndef OTA_REBOOT_DELAY_MS
#define OTA_REBOOT_DELAY_MS 3000
#endif

// Bytes requested per ranged HTTP GET. Small enough that the modem's HTTP
// buffer can hand over a whole chunk without stalling, large enough to keep
// per-request overhead reasonable over a cellular link.
#ifndef OTA_CHUNK_BYTES
#define OTA_CHUNK_BYTES 32768
#endif

// Consecutive zero-progress chunk requests tolerated before giving up.
#ifndef OTA_MAX_STALLS
#define OTA_MAX_STALLS 5
#endif

// Full download+verify attempts before reporting failure. A digest mismatch
// at 100% downloaded is a plausible transient fault, not a permanent one: a
// chunk retry after a stall tears down and rebuilds the modem's HTTP session,
// and bytes already in flight for the abandoned request have nowhere defined
// to go but the RX buffer the next request starts reading from. One retry
// from scratch is far cheaper than leaving a human to notice the failure and
// re-push the command by hand.
#ifndef OTA_MAX_FULL_ATTEMPTS
#define OTA_MAX_FULL_ATTEMPTS 3
#endif

// Overall budget for one download attempt. The backend signs the download URL
// with a one-hour JWT, so grinding on past this point can only fail on an
// expired token -- better to abort cleanly and let the next poll retry with a
// freshly signed URL. Without this, slow progress that never stalls outright
// could keep the loop blocked indefinitely.
#ifndef OTA_TOTAL_TIMEOUT_MS
#define OTA_TOTAL_TIMEOUT_MS 2700000UL   // 45 min
#endif

// Optional progress hook, so the LCD can show download state during the
// (minutes-long) blocking download. Set it from the sketch; leave it null to
// disable. Signature: (percent 0..100, phase label).
typedef void (*OtaProgressFn)(int pct, const char *phase);
extern OtaProgressFn otaProgressCb;

inline void setupOTA()
{
  otaInProgress = false;
  otaStatus = "";
}

// ==================== Streaming SHA-256 ====================
// The generic mbedtls_md_* API is used instead of mbedtls_sha256_*: its symbol
// names are identical across the mbedTLS 2.x and 3.x builds shipped by
// different ESP32 Arduino cores, whereas mbedtls_sha256_starts() was renamed
// to/from mbedtls_sha256_starts_ret() between those versions.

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
};

// ==================== Firmware Download ====================
// The backend's download route honours ?start=&end= byte ranges, so the image
// is pulled in bounded chunks with a fresh HTTP session each time rather than
// trying to drag a whole multi-hundred-KB binary through one modem session.
//
// Resume is implicit: every byte handed to the callback is flashed immediately
// and counted, so the next request simply asks for whatever is left. A chunk
// that dies halfway costs nothing -- the following request picks up at the
// exact byte offset reached.
//
// If the far end ignores range parameters and returns the whole body, the
// first request completes the image in one pass, which is also correct. A
// server that honours `end` but ignores `start` would produce a corrupt image;
// that is precisely what the SHA-256 check below exists to catch.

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
// and leaves nothing open: Update.abort() has already run either way, so the
// caller is free to try again from scratch or give up.
//
// Deliberately does not touch otaInProgress or call reportFirmwareStatus --
// those are the outer performOTA()'s job, since it decides whether a failure
// here means "retry" or "give up," and the dashboard should see one status
// per real attempt, not one per internal retry.
inline bool performOTAAttempt(const String &fwUrl, const String &version,
                              size_t totalSize, const String &expectedSha256,
                              String &failReasonOut)
{
  if (!Update.begin(totalSize, U_FLASH))
  {
    Serial.printf("[OTA] Update.begin failed (err %d)\n", Update.getError());
    failReasonOut = "No OTA partition for " + String((unsigned)totalSize) + " bytes";
    return false;
  }

  Sha256Stream sha;
  if (!sha.begin())
  {
    // Cannot verify, so do not flash. Aborting here leaves the running image
    // untouched, which is always the safe outcome.
    Serial.println("[OTA] SHA-256 context unavailable -- aborting rather than flashing unverified");
    Update.abort();
    failReasonOut = "sha256 context unavailable";
    return false;
  }

  const unsigned long startedAt = millis();
  size_t written = 0;
  int lastPct = -1;
  int stalls = 0;
  bool failed = false;
  String &failReason = failReasonOut;

  while (written < totalSize && !failed)
  {
    if (millis() - startedAt > OTA_TOTAL_TIMEOUT_MS)
    {
      failed = true;
      failReason = "timed out after " + String((unsigned long)((millis() - startedAt) / 60000UL))
                 + " min at " + String((unsigned long)written) + "/" + String((unsigned long)totalSize);
      break;
    }

    const size_t remaining = totalSize - written;
    const size_t want = (remaining < (size_t)OTA_CHUNK_BYTES) ? remaining : (size_t)OTA_CHUNK_BYTES;
    const size_t before = written;

    long got = gsmHttpGetBody(
      otaRangeUrl(fwUrl, written, written + want),
      [&](uint8_t *data, size_t len, size_t, size_t) -> bool
      {
        // Never write past the declared image size, however much the server sends.
        if (written + len > totalSize) len = totalSize - written;
        if (len == 0) return false;

        if (Update.write(data, len) != len)
        {
          failed = true;
          failReason = "flash write failed at " + String((unsigned long)written);
          return false;
        }

        sha.update(data, len);
        written += len;

        int pct = (int)((written * 100UL) / totalSize);
        if (pct != lastPct)
        {
          lastPct = pct;
          otaStatus = String(pct) + "%";
          Serial.printf("[OTA] %d%% (%u/%u KB)\n", pct,
                        (unsigned)(written / 1024), (unsigned)(totalSize / 1024));
          if (otaProgressCb) otaProgressCb(pct, "DOWNLOAD");
        }
        return true;
      });

    if (failed) break;

    if (written == before)
    {
      if (++stalls >= OTA_MAX_STALLS)
      {
        failed = true;
        failReason = "stalled at " + String((unsigned long)written) + "/" + String((unsigned long)totalSize);
        break;
      }
      Serial.printf("[OTA] No progress at %u bytes (request returned %ld), retry %d/%d\n",
                    (unsigned)written, got, stalls, OTA_MAX_STALLS);
      delay(1000UL * stalls);
      continue;
    }

    stalls = 0;
  }

  // ---- Verify before committing ----
  if (!failed)
  {
    String actual = sha.finishHex();
    String expect = expectedSha256;
    expect.toLowerCase();

    if (actual.length() != 64 || actual != expect)
    {
      failed = true;
      failReason = "sha256 mismatch";
      Serial.println("[OTA] DIGEST MISMATCH -- refusing to boot this image");
      Serial.println("[OTA]   expected: " + expect);
      Serial.println("[OTA]   actual  : " + actual);
    }
    else
    {
      Serial.println("[OTA] SHA-256 verified");
    }
  }
  else
  {
    sha.cancel();
  }

  if (failed)
  {
    Serial.println("[OTA] Attempt failed: " + failReason);
    Update.abort();
    if (otaProgressCb) otaProgressCb(lastPct < 0 ? 0 : lastPct, "FAILED");
    return false;
  }

  if (Update.hasError() || !Update.end())
  {
    failReasonOut = "finalize failed (err " + String(Update.getError()) + ")";
    Serial.println("[OTA] " + failReasonOut);
    Update.abort();
    if (otaProgressCb) otaProgressCb(lastPct < 0 ? 0 : lastPct, "FAILED");
    return false;
  }

  Serial.println("[OTA] SHA-256 verified, image flashed and ready to boot v" + version);
  if (otaProgressCb) otaProgressCb(100, "DONE");
  return true;
}

// Downloads, flashes and verifies a firmware image, retrying the whole
// download from scratch up to OTA_MAX_FULL_ATTEMPTS times on failure.
//
// A retry-from-scratch is the right response to the one failure mode this
// pipeline cannot fully prevent on its own: a chunk retry after a stalled
// read tears down and rebuilds the modem's HTTP session, and any bytes the
// modem was still mid-flight on for the abandoned request have nowhere
// defined to go but the RX buffer the next request starts reading from.
// drainSerialQuiet() (see simcom_gsm.h) closes most of that gap, but "most"
// is not "certain" on hardware whose exact UART timing we don't control --
// so a digest mismatch here is treated as a plausible transient fault rather
// than a reason to give up immediately, as it would have been otherwise:
// it had downloaded 100% of the image and still failed verification.
//
// Returns true when a verified image is staged in the inactive OTA
// partition. The caller is responsible for rebooting -- this deliberately
// does not restart, so the command-acknowledgement round trip can complete
// first.
//
// expectedSha256 is mandatory, not defaulted: an unverified image is refused
// below, so a caller that cannot supply a digest should not reach this at all.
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

  // An image is never flashed without a digest to check it against.
  //
  // The backend's Firmware schema makes sha256 mandatory and every response
  // that carries firmware_url also carries sha256, so a missing digest means
  // something is wrong rather than merely unavailable. It is also the only
  // defence against the one failure mode this chunked download cannot detect
  // on its own: a server that honours `end` but ignores `start` would return
  // overlapping ranges and assemble a plausible-looking but corrupt image.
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
    if (performOTAAttempt(fwUrl, version, totalSize, expectedSha256, failReason))
    {
      otaStatus = "Completed";
      reportFirmwareStatus("success", version);
      otaInProgress = false;
      return true;
    }

    if (attempt < OTA_MAX_FULL_ATTEMPTS)
    {
      Serial.printf("[OTA] Retrying from scratch (%d/%d)...\n", attempt + 1, OTA_MAX_FULL_ATTEMPTS);
      delay(2000);
    }
  }

  Serial.println("[OTA] FAILED after " + String(OTA_MAX_FULL_ATTEMPTS) + " attempts: " + failReason);
  otaStatus = "Failed";
  reportFirmwareStatus("failed", failReason + " (after " + String(OTA_MAX_FULL_ATTEMPTS) + " attempts)");
  otaInProgress = false;
  return false;
}

// Asks the backend whether a newer build exists and installs it if so.
// Returns true when a verified image is staged (caller should reboot).
inline bool checkForOTAUpdate()
{
  if (otaInProgress || !gsmReady) return false;

  String url, version, sha256;
  size_t size = 0;

  if (!checkOTAUpdate(url, version, size, sha256))
    return false;

  Serial.println("[OTA] Update available: v" + version);
  return performOTA(url, version, size, sha256);
}
