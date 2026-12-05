#pragma once

#include <functional>
#include <HardwareSerial.h>
#include <ArduinoJson.h>
#include "firmware.h"
#include "device_id.h"
#include "watchdog.h"

// SHARED FILE: an identical copy lives in Dtms/ and swapper/ (Arduino can
// only include files from the sketch's own folder). tests/check_shared.sh
// fails CI if the copies differ. Edit one, then copy it to the other.
//
// Board-specific settings come from each sketch's firmware.h:
//   GSM_RX, GSM_TX   ESP32 pins for the modem UART
// and the sketch defines `String gsmAPN` (the cellular APN).

#if !defined(GSM_RX) || !defined(GSM_TX)
#error "Define GSM_RX and GSM_TX (ESP32 pins for the modem UART) in firmware.h"
#endif

extern HardwareSerial SerialGSM;
extern String gsmAPN;

inline String httpCmd(const String &cmd, unsigned long waitTime, bool exitOnOk = true);
extern bool gsmReady;
extern unsigned long lastGSMRetry;

// ==================== Serial helpers ====================

// Swallows modem output up to and including a terminating "OK\r\n".
inline void consumeOK(unsigned long timeout_ms)
{
  unsigned long t = millis();
  const char pattern[] = "OK\r\n";
  int match = 0;
  while (millis() - t < timeout_ms)
  {
    while (SerialGSM.available())
    {
      char c = SerialGSM.read();
      if (c == pattern[match]) { match++; if (pattern[match] == 0) return; }
      else { match = (c == pattern[0]) ? 1 : 0; }
    }
  }
}

// Swallows modem output up to either "OK\r\n" or "ERROR\r\n".
inline void consumeOKorError(unsigned long timeout_ms)
{
  unsigned long t = millis();
  String buf;
  while (millis() - t < timeout_ms)
  {
    while (SerialGSM.available())
    {
      buf += (char)SerialGSM.read();
      if (buf.endsWith("OK\r\n") || buf.endsWith("ERROR\r\n")) return;
      if (buf.length() > 64) buf.remove(0, 32);
    }
  }
}

inline void drainSerial()
{
  while (SerialGSM.available()) { SerialGSM.read(); delay(1); }
}

// Reads and discards bytes until the line has been quiet for `quietMs`, or
// `maxMs` total elapses either way.
//
// This exists for the moment right after we give up on a request -- whether
// it completed, stalled, or errored. A give-up is a decision we make on our
// side; the modem does not know about it and can keep delivering bytes for
// the old request after we've moved on. drainSerial() only empties what has
// already arrived, so trailing bytes that are still in flight land in the
// RX buffer just after it returns and sit there until the next read -- which
// is the next AT command's response parser, or the next download's segment
// scanner. consumeOK() has the same gap, plus it stops the moment it sees
// the ASCII bytes "OK\r\n" anywhere in the stream, which binary firmware data
// can produce by coincidence, stopping it early and leaving the rest queued.
// Waiting for actual silence on the line is the only reliable way to be sure
// nothing from the old request is still waiting to confuse the next one.
inline void drainSerialQuiet(unsigned long quietMs, unsigned long maxMs)
{
  unsigned long start = millis();
  unsigned long lastByte = millis();
  while (millis() - lastByte < quietMs && millis() - start < maxMs)
  {
    if (SerialGSM.available())
    {
      SerialGSM.read();
      lastByte = millis();
    }
  }
}

inline void sendAT(const String &cmd, unsigned int waitTime = 2000)
{
  SerialGSM.println(cmd);
  unsigned long start = millis();
  String resp;
  while (millis() - start < waitTime)
  {
    while (SerialGSM.available())
    {
      char c = SerialGSM.read();
      resp += c;
      if (resp.endsWith("OK\r\n") || resp.endsWith("ERROR\r\n"))
        goto done;
    }
 }
done:;
}

// How long initGSM() waits for the modem to answer AT on the first call after
// power-on. The ESP32 boots in under a second, but the A7677S needs roughly
// 10-20 s after power is applied before it answers.
#ifndef GSM_BOOT_TIMEOUT_MS
#define GSM_BOOT_TIMEOUT_MS 30000UL
#endif

// How long to wait for the SIM after the modem answers. The SIM is often not
// ready for a few seconds after the modem itself is.
#ifndef GSM_SIM_TIMEOUT_MS
#define GSM_SIM_TIMEOUT_MS 20000UL
#endif

// (Re)opens the modem UART at `baud`. The RX buffer size has to be set before
// begin() each time.
inline void openGsmPort(unsigned long baud)
{
  SerialGSM.end();
  delay(20);
  SerialGSM.setRxBufferSize(16384);
  SerialGSM.begin(baud, SERIAL_8N1, GSM_RX, GSM_TX);
  delay(50);
  drainSerial();
}

// Sends AT and waits up to `waitMs` for OK.
inline bool probeAT(unsigned long waitMs)
{
  drainSerial();
  SerialGSM.println("AT");
  String r;
  unsigned long t = millis();
  while (millis() - t < waitMs)
  {
    while (SerialGSM.available()) r += (char)SerialGSM.read();
    if (r.indexOf("OK") >= 0) return true;
  }
  return false;
}

// Finds the modem's baud rate, trying 921600 and 115200 in turn until it
// answers or `budgetMs` runs out. Returns the baud rate, or 0.
//
// The port is reopened at each rate on every try. The old code reopened it
// only when switching to 115200 and never switched back, so once a first
// attempt had failed (modem still booting), every later retry probed at
// 115200 while the modem listened at 921600, and the board never came online.
inline unsigned long findModemBaud(unsigned long budgetMs)
{
  const unsigned long bauds[] = { 921600, 115200 };
  const unsigned long start = millis();

  for (;;)
  {
    for (unsigned long baud : bauds)
    {
      openGsmPort(baud);
      if (probeAT(700) || probeAT(700)) return baud;
    }
    watchdogFeed();
    if (millis() - start >= budgetMs) return 0;
    Serial.println("[GSM] No answer yet, modem may still be starting...");
    delay(500);
  }
}

inline bool initGSM()
{
  // The first call after power-on waits for the modem to boot. Later calls
  // (retries every 30 s) come long after it is powered, so a short wait is
  // enough and the meters are not left unread for long.
  static bool firstCall = true;
  const unsigned long budget = firstCall ? GSM_BOOT_TIMEOUT_MS : 6000UL;
  firstCall = false;

  Serial.println("[GSM] Initializing A7677S...");

  unsigned long baud = findModemBaud(budget);
  if (baud == 0)
  {
    Serial.printf("[GSM] Module not responding at 921600 or 115200 baud (waited %lu s). "
                  "Check power and wiring (ESP32 RX %d <- modem TX, ESP32 TX %d -> modem RX).\n",
                  budget / 1000UL, GSM_RX, GSM_TX);
    return false;
  }
  Serial.printf("[GSM] Module found at %lu baud\n", baud);

  if (baud != 921600)
  {
    // Switch the modem to 921600 (it saves the setting) and follow it. If it
    // does not answer at the new rate, carry on at the old one.
    sendAT("AT+IPREX=921600", 1000);
    SerialGSM.flush();
    openGsmPort(921600);
    if (probeAT(700) || probeAT(700))
    {
      Serial.println("[GSM] Upgraded to 921600 baud");
    }
    else
    {
      Serial.println("[GSM] No answer at 921600, staying at 115200");
      openGsmPort(115200);
    }
  }

  // Wait for the SIM.
  {
    String cpinResp;
    bool simReady = false;
    unsigned long t = millis();
    while (millis() - t < GSM_SIM_TIMEOUT_MS)
    {
      watchdogFeed();
      cpinResp = httpCmd("AT+CPIN?", 1000);
      if (cpinResp.indexOf("+CPIN: READY") >= 0) { simReady = true; break; }
      delay(1000);
    }
    if (!simReady)
    {
      cpinResp.trim();
      Serial.println("[GSM] SIM not ready after " + String(GSM_SIM_TIMEOUT_MS / 1000UL)
                     + " s. Last reply: " + cpinResp);
      return false;
    }
  }

  sendAT("ATE0");

  Serial.println("[GSM] Checking network...");
  for (int r = 0; r < 20; r++)
  {
    watchdogFeed();   // registration can take up to ~100 s
    while (SerialGSM.available()) SerialGSM.read();
    SerialGSM.println("AT+CREG?");
    String resp;
    unsigned long t = millis();
    while (millis() - t < 2000)
    {
      while (SerialGSM.available())
      {
        char c = SerialGSM.read();
        resp += c;
      }
    }
    if (resp.indexOf("+CREG: 0,1") >= 0 || resp.indexOf("+CREG: 0,5") >= 0)
    {
      Serial.println("[GSM] Network registered!");
      break;
    }
    if (r == 19)
    {
      Serial.println("[GSM] Network registration failed");
      return false;
    }
    delay(3000);
  }

  sendAT(String("AT+CGDCONT=1,\"IP\",\"") + gsmAPN + "\"", 3000);
  sendAT("AT+CGATT=1", 5000);

  Serial.println("[GSM] Activating PDP context...");
  for (int r = 0; r < 5; r++)
  {
    watchdogFeed();   // each attempt can take ~18 s
    sendAT("AT+CGACT=1,1", 15000);
    while (SerialGSM.available()) SerialGSM.read();
    SerialGSM.println("AT+CGACT?");
    String actResp;
    unsigned long t = millis();
    while (millis() - t < 3000)
    {
      while (SerialGSM.available())
      {
        char c = SerialGSM.read();
        actResp += c;
      }
    }
    if (actResp.indexOf("+CGACT: 1,1") >= 0) break;
    if (r == 4)
    {
      Serial.println("[GSM] PDP context activation failed");
      return false;
    }
  }

  sendAT("AT+CGPADDR=1", 3000);

  sendAT("AT+HTTPTERM", 1000);
  delay(100);
  String initResp = httpCmd("AT+HTTPINIT", 3000);
  if (initResp.indexOf("ERROR") >= 0)
  {
    Serial.println("[GSM] HTTPINIT failed");
    return false;
  }

  httpCmd("AT+CSSLCFG=\"sslversion\",0,4", 500);
  httpCmd("AT+CSSLCFG=\"authmode\",0,0", 500);
  httpCmd("AT+CSSLCFG=\"ignorelocaltime\",0,1", 500);
  httpCmd("AT+CSSLCFG=\"enableSNI\",0,1", 500);

  return true;
}

inline String httpCmd(const String &cmd, unsigned long waitTime, bool exitOnOk)
{
  SerialGSM.println(cmd);
  unsigned long start = millis();
  String resp;
  while (millis() - start < waitTime)
  {
    while (SerialGSM.available())
    {
      char c = SerialGSM.read();
      resp += c;
      if (exitOnOk && (resp.endsWith("OK\r\n") || resp.endsWith("ERROR\r\n")))
        goto done;
    }
  }
done:
  return resp;
}

inline String httpActionCmd(int method, unsigned long timeout)
{
  String cmd = "AT+HTTPACTION=" + String(method);
  SerialGSM.println(cmd);
  unsigned long start = millis();
  String resp;
  int actionIdx = -1;
  unsigned long lastFeed = millis();
  while (millis() - start < timeout)
  {
    // The server round trip can take up to `timeout` (60-120 s), longer than
    // the watchdog allows, so keep it fed while waiting.
    if (millis() - lastFeed > 5000) { watchdogFeed(); lastFeed = millis(); }

    while (SerialGSM.available())
    {
      char c = SerialGSM.read();
      resp += c;
      if (actionIdx < 0) actionIdx = resp.lastIndexOf("+HTTPACTION:");
      if (actionIdx >= 0 && resp.endsWith("\r\n"))
      {
        delay(5);
        while (SerialGSM.available())
        {
          char d = SerialGSM.read();
          resp += d;
        }
        goto done;
      }
    }
  }
done:
  return resp;
}

inline bool waitPrompt(unsigned long timeout)
{
  unsigned long t = millis();
  String buf;
  while (millis() - t < timeout)
  {
    while (SerialGSM.available())
    {
      char c = SerialGSM.read();
      buf += c;
      if (c == '>' || buf.indexOf("DOWNLOAD") >= 0) return true;
    }
  }
  Serial.println("[HTTP] Prompt timeout");
  return false;
}

inline bool httpSetupSession();

// ==================== HTTP response helpers ====================

// Extracts the status code and body length from a "+HTTPACTION: <m>,<code>,<len>"
// line. Returns false when no action line was seen at all (modem timed out).
inline bool parseHttpAction(const String &resp, int &outCode, long &outLen)
{
  outCode = 0;
  outLen = 0;

  int idx = resp.lastIndexOf("+HTTPACTION:");
  if (idx < 0) return false;

  int c1 = resp.indexOf(',', idx + 12);
  if (c1 < 0) return false;
  int c2 = resp.indexOf(',', c1 + 1);
  if (c2 < 0) return false;

  outCode = resp.substring(c1 + 1, c2).toInt();

  int c3 = resp.indexOf(',', c2 + 1);
  int cr = resp.indexOf('\r', c2 + 1);
  int end;
  if (c3 > 0 && (cr < 0 || c3 < cr)) end = c3;
  else if (cr > 0)                   end = cr;
  else                               end = resp.length();
  outLen = resp.substring(c2 + 1, end).toInt();

  return true;
}

// Prints modem output with control characters made visible, for diagnostics.
inline void printEscaped(const char *label, const String &s, size_t maxLen = 160)
{
  Serial.print(label);
  Serial.print(" \"");
  for (size_t i = 0; i < s.length() && i < maxLen; i++)
  {
    char c = s[i];
    if (c == '\r')               Serial.print("\\r");
    else if (c == '\n')          Serial.print("\\n");
    else if (c >= 32 && c < 127) Serial.print(c);
    else                         Serial.printf("\\x%02X", (uint8_t)c);
  }
  if (s.length() > maxLen) Serial.print("...");
  Serial.println("\"");
}

// Pulls a small text response body out of the modem buffer via AT+HTTPREAD.
//
// `bodyLen` is the length from "+HTTPACTION: <m>,<code>,<len>". A value of
// 0 does NOT mean the body is empty: the modem reports 0 when it did not know
// the length in advance, and the body can still be read. So 0 is treated as
// unknown and up to 4 KB is requested.
//
// The modem replies "OK", then "+HTTPREAD: <len>" and the body, then
// "+HTTPREAD: 0". Reading stops at that terminator, or after 300 ms of
// silence once body data has arrived, or after 3 s. (The old code always
// waited the full 3 s, adding 3 s to every telemetry POST and command poll.)
inline bool readHttpBody(String *responseBody, long bodyLen)
{
  if (responseBody == nullptr) return true;

  long want = (bodyLen > 0) ? bodyLen : 4096;
  if (want > 4096) want = 4096;

  drainSerial();
  SerialGSM.print("AT+HTTPREAD=0,");
  SerialGSM.println(want);

  String readResp;
  unsigned long start = millis();
  unsigned long lastByte = millis();
  while (millis() - start < 3000)
  {
    while (SerialGSM.available())
    {
      readResp += (char)SerialGSM.read();
      lastByte = millis();
    }

    if (readResp.indexOf("+HTTPREAD: 0\r\n") >= 0) break;
    if (readResp.endsWith("ERROR\r\n")) break;

    // Body has started and the line has gone quiet: the modem is done even
    // if it does not send the terminator.
    if (readResp.indexOf("+HTTPREAD:") >= 0 && millis() - lastByte > 300) break;
  }

  int rIdx = readResp.indexOf("+HTTPREAD:");
  int nl = (rIdx >= 0) ? readResp.indexOf("\r\n", rIdx) : -1;
  if (nl < 0)
  {
    Serial.printf("[HTTP] No body in AT+HTTPREAD reply (declared length %ld)\n", bodyLen);
    printEscaped("[HTTP] raw:", readResp);
    return false;
  }

  int endIdx = readResp.indexOf("\r\n+HTTPREAD: 0", nl + 2);
  int okIdx = readResp.indexOf("\r\nOK\r\n", nl + 2);
  int cut = -1;
  if (endIdx >= 0 && okIdx >= 0) cut = (endIdx < okIdx) ? endIdx : okIdx;
  else if (endIdx >= 0) cut = endIdx;
  else if (okIdx >= 0) cut = okIdx;
  else
  {
    // No terminator: take everything after the header, minus a trailing
    // line ending.
    cut = readResp.length();
    while (cut > nl + 2 && (readResp[cut - 1] == '\r' || readResp[cut - 1] == '\n')) cut--;
  }

  *responseBody = readResp.substring(nl + 2, cut);

  if (responseBody->length() == 0)
  {
    Serial.printf("[HTTP] Empty body in AT+HTTPREAD reply (declared length %ld)\n", bodyLen);
    printEscaped("[HTTP] raw:", readResp);
    return false;
  }
  return true;
}

// ==================== HTTP POST / GET ====================
//
// Attempt 1 reuses the live modem HTTP session. Attempts 2 and 3 tear the
// session down and rebuild it after a short backoff, which is what recovers
// the common "modem session wedged but PDP context still up" failure.
//
// A 4xx is a deliberate server-side rejection and is never retried; resending
// a rejected payload only burns cellular data.

// Outcome of an HTTP request.
//
// `status` is what lets a caller tell "the server rejected this payload" from
// "the link is down" -- a distinction that matters, because tearing down the
// modem in response to a 4xx produces an unbreakable reject/reinit loop.
//
// `bodyRead` is reported separately from `ok`: a request can be delivered and
// acted on by the server while its response body fails to come back out of
// the modem buffer. For a command poll that means a command was consumed and
// lost, which the caller needs to know about but must not treat as a
// transport failure.
struct HttpResult
{
  bool ok = false;        // request completed with a 2xx
  int  status = 0;        // HTTP status, or 0 if the request never completed
  bool bodyRead = false;  // a response body was asked for and successfully read

  explicit operator bool() const { return ok; }
};

inline HttpResult httpPost(const String &path, const String &payload, String *responseBody = nullptr)
{
  HttpResult res;
  if (!gsmReady) return res;

  const String url = String(API_SERVER) + path;

  for (int attempt = 0; attempt < 3; attempt++)
  {
    if (attempt > 0)
    {
      delay(attempt * 500);
      if (!httpSetupSession()) { gsmReady = false; return res; }
    }

    httpCmd("AT+HTTPPARA=\"CONTENT\",\"application/json\"", 200);
    httpCmd("AT+HTTPPARA=\"REDIR\",1", 200);

    if (httpCmd("AT+HTTPPARA=\"URL\",\"" + url + "\"", 500).indexOf("ERROR") >= 0)
    {
      Serial.println("[HTTP] URL setup failed");
      continue;
    }

    drainSerial();
    SerialGSM.print("AT+HTTPDATA=");
    SerialGSM.print(payload.length());
    SerialGSM.println(",1000");

    if (!waitPrompt(5000))
    {
      Serial.println("[HTTP] No prompt after HTTPDATA");
      continue;
    }

    SerialGSM.println(payload);
    consumeOKorError(500);

    int code = 0;
    long bodyLen = 0;
    if (!parseHttpAction(httpActionCmd(1, 60000), code, bodyLen))
    {
      Serial.println("[HTTP] POST: no HTTPACTION response");
      continue;
    }

    res.status = code;

    if (code >= 200 && code < 300)
    {
      res.ok = true;
      res.bodyRead = readHttpBody(responseBody, bodyLen);
      if (responseBody != nullptr && !res.bodyRead)
        Serial.printf("[HTTP] POST %s: delivered but response body unreadable\n", path.c_str());
      return res;
    }

    if (code >= 400 && code < 500)
    {
      Serial.printf("[HTTP] POST %s rejected: %d\n", path.c_str(), code);
      return res;
    }

    Serial.printf("[HTTP] POST failed: %d (attempt %d/3)\n", code, attempt + 1);
  }

  return res;
}

inline HttpResult httpGet(const String &path, String *responseBody = nullptr)
{
  HttpResult res;
  if (!gsmReady) return res;

  const String url = String(API_SERVER) + path;

  for (int attempt = 0; attempt < 3; attempt++)
  {
    if (attempt > 0)
    {
      delay(attempt * 500);
      if (!httpSetupSession()) { gsmReady = false; return res; }
    }

    httpCmd("AT+HTTPPARA=\"REDIR\",1", 200);

    if (httpCmd("AT+HTTPPARA=\"URL\",\"" + url + "\"", 500).indexOf("ERROR") >= 0)
      continue;

    int code = 0;
    long bodyLen = 0;
    if (!parseHttpAction(httpActionCmd(0, 30000), code, bodyLen))
    {
      Serial.println("[HTTP] GET: no HTTPACTION response");
      continue;
    }

    res.status = code;

    if (code >= 200 && code < 300)
    {
      res.ok = true;
      res.bodyRead = readHttpBody(responseBody, bodyLen);
      return res;
    }

    if (code >= 400 && code < 500)
    {
      Serial.printf("[HTTP] GET %s rejected: %d\n", path.c_str(), code);
      return res;
    }

    Serial.printf("[HTTP] GET failed: %d (attempt %d/3)\n", code, attempt + 1);
  }

  return res;
}

// ==================== HTTP Session Helpers ====================

inline bool httpSetupSession()
{
  // Cheap insurance against the same spillover problem: if the previous
  // session ended abruptly (a download stall, a dropped connection) there may
  // be bytes still arriving for it. This returns almost immediately when the
  // line is already quiet, which is the common case, so it doesn't meaningfully
  // slow down an ordinary telemetry POST's retry.
  drainSerialQuiet(150, 1000);

  httpCmd("AT+HTTPTERM", 500);

  // Now a rare event (once per OTA attempt rather than once per chunk, see
  // gsmHttpReadRange()), so the extra settle time costs little. Give the
  // modem room to finish flushing anything left over from the torn-down
  // session's TCP connection before a new one starts, then drain whatever
  // that produced -- closing the gap drainSerialQuiet() alone cannot: bytes
  // still in flight when we call it have nothing to drain yet.
  delay(600);
  drainSerialQuiet(200, 1500);

  if (httpCmd("AT+HTTPINIT", 3000).indexOf("ERROR") >= 0) return false;
  httpCmd("AT+CSSLCFG=\"sslversion\",0,4", 500);
  httpCmd("AT+CSSLCFG=\"authmode\",0,0", 500);
  httpCmd("AT+CSSLCFG=\"ignorelocaltime\",0,1", 500);
  httpCmd("AT+CSSLCFG=\"enableSNI\",0,1", 500);
  httpCmd("AT+HTTPPARA=\"REDIR\",1", 200);
  httpCmd("AT+HTTPPARA=\"TIMEOUT\",180", 200);
  httpCmd("AT+HTTPPARA=\"BREAK\",0", 200);
  httpCmd("AT+HTTPPARA=\"BUFFER\",0", 200);
  return true;
}

// ==================== Signal Quality / Network Clock ====================

// Received signal strength in dBm, or 0 when unknown.
// AT+CSQ reports a 0..31 scale (99 = not detectable); dBm = -113 + 2 * rssi.
inline int gsmSignalDbm()
{
  if (!gsmReady) return 0;

  drainSerial();
  String resp = httpCmd("AT+CSQ", 1500);

  int idx = resp.indexOf("+CSQ:");
  if (idx < 0) return 0;

  int comma = resp.indexOf(',', idx);
  if (comma < 0) return 0;

  int raw = resp.substring(idx + 5, comma).toInt();
  if (raw < 0 || raw > 31) return 0;

  return -113 + (2 * raw);
}

// Network clock as reported by AT+CCLK? ("yy/MM/dd,hh:mm:ss+zz"), or an empty
// string when the modem has not acquired real time from the network.
//
// A modem that never received an NITZ time sync does not error on AT+CCLK? --
// it answers with its power-on default, "70/01/01,00:00:xx+00" (1 Jan 1970,
// seconds since boot). That is a well-formed, quoted response, so a caller
// checking only for a non-empty string treats it as a successful sync. The
// year is checked here so that default is reported as "no time" rather than
// as a plausible-looking clock reading.
inline String gsmNetworkTime()
{
  if (!gsmReady) return "";

  drainSerial();
  String resp = httpCmd("AT+CCLK?", 1500);

  int q1 = resp.indexOf('"');
  if (q1 < 0) return "";
  int q2 = resp.indexOf('"', q1 + 1);
  if (q2 < 0) return "";

  String clock = resp.substring(q1 + 1, q2);

  // "yy/MM/dd,..." -- two digits of year at the front.
  if (clock.length() < 2) return "";
  int year = clock.substring(0, 2).toInt();
  if (year < 24)   // modem never synced; this is the 1970 power-on default
    return "";

  return clock;
}

// ==================== Streaming Binary Download ====================
// Issues a GET on an already-open HTTP session and feeds the response body to
// a callback. The modem answers AT+HTTPREAD with multi-segment framing:
//
//   OK
//
//   +HTTPREAD: 1024
//   <1024 raw bytes>
//   +HTTPREAD: 1024
//   <1024 raw bytes>
//   ...
//   +HTTPREAD: 0
//
// By the time AT+HTTPACTION reports "+HTTPACTION: 0,206,<len>", the modem has
// already downloaded the whole body into its own memory. AT+HTTPREAD then
// pumps those bytes out at full UART speed (921600 baud, ~90 KB/s) with no
// network involvement. So a gap in the middle of AT+HTTPREAD is never a slow
// network. It means the ESP32 dropped bytes on its side and is now waiting
// for bytes the modem already sent.
//
// Dropped bytes shift everything that follows: the segment counter eats into
// the next "\r\n+HTTPREAD: 1024\r\n" header and treats it as payload. That is
// what corrupts the image while the byte count still reaches 100%. The
// framing check below catches the shift: after the first segment, the only
// bytes allowed between segments are '\r' and '\n'. Anything else means the
// stream lost alignment, and the chunk is reported as dirty.

typedef std::function<bool(uint8_t *data, size_t len, size_t totalWritten, size_t totalSize)> StreamCallback;

// Why a range read ended. Only ReadOk means every declared byte arrived with
// intact framing.
enum class RangeReadStatus
{
  Ok,            // all contentLen bytes received, framing intact
  RequestFailed, // URL rejected, no HTTPACTION, or non-2xx status
  Stalled,       // no byte for stallTimeout ms during AT+HTTPREAD
  FramingError,  // garbage between segments, or a malformed segment header
  Aborted        // the callback refused data
};

inline const char *rangeReadStatusName(RangeReadStatus s)
{
  switch (s)
  {
    case RangeReadStatus::Ok:            return "ok";
    case RangeReadStatus::RequestFailed: return "request failed";
    case RangeReadStatus::Stalled:       return "stalled";
    case RangeReadStatus::FramingError:  return "framing error";
    case RangeReadStatus::Aborted:       return "aborted";
  }
  return "unknown";
}

// Reads one ranged GET on the current session.
//
// The callback must be cheap. It runs while the modem is streaming at full
// UART speed, so anything slow here (flash writes, serial printing) lets the
// RX buffer overflow and drops bytes. The OTA code copies
// into RAM only and does its flash work after this returns.
//
// `contentLenOut` receives the body length the server declared, so the
// caller can check it against the range it asked for.
inline RangeReadStatus gsmHttpReadRange(const String &url, StreamCallback cb,
                                        size_t &receivedOut, long &contentLenOut,
                                        unsigned long actionTimeout = 120000,
                                        unsigned long stallTimeout = 10000)
{
  receivedOut = 0;
  contentLenOut = 0;
  if (!gsmReady) return RangeReadStatus::RequestFailed;

  if (httpCmd("AT+HTTPPARA=\"URL\",\"" + url + "\"", 1000).indexOf("ERROR") >= 0)
  {
    Serial.println("[HTTP] Download URL rejected by modem");
    return RangeReadStatus::RequestFailed;
  }
  httpCmd("AT+HTTPPARA=\"CONTENT\",\"application/octet-stream\"", 200);

  int code = 0;
  long contentLen = 0;
  if (!parseHttpAction(httpActionCmd(0, actionTimeout), code, contentLen))
  {
    Serial.println("[HTTP] Download: no HTTPACTION response");
    return RangeReadStatus::RequestFailed;
  }

  // 206 Partial Content is the expected reply to a ranged request.
  if ((code != 200 && code != 206) || contentLen <= 0)
  {
    Serial.printf("[HTTP] Download rejected: code=%d len=%ld\n", code, contentLen);
    return RangeReadStatus::RequestFailed;
  }
  contentLenOut = contentLen;

  drainSerial();
  SerialGSM.print("AT+HTTPREAD=");
  SerialGSM.println(contentLen);

  const char prefix[] = "+HTTPREAD: ";
  const size_t prefixLen = sizeof(prefix) - 1;
  const unsigned long HEADER_LINE_TIMEOUT = 2000;

  // How long to wait for the "+HTTPREAD: 0" terminator once every declared
  // byte has arrived. If it never comes, the chunk is still accepted (the
  // final SHA-256 check remains as a backstop), so a modem that omits the
  // terminator cannot block OTA.
  const unsigned long TERMINATOR_TIMEOUT = 1500;

  uint8_t buf[1024];
  size_t total = 0;
  size_t pPos = 0;
  size_t segRemain = 0;
  bool sawFirstSegment = false;
  bool done = false;
  RangeReadStatus status = RangeReadStatus::Ok;
  unsigned long last = millis();

  // The bytes between one segment's data and the next header (normally
  // "\r\n"). The first gap in a response is remembered and every later gap
  // must match it. A loss of one or two data bytes makes the parser swallow
  // part of a separator, and this comparison is what catches that.
  String gap;
  String firstGap;
  bool haveFirstGap = false;

  while (!done)
  {
    const bool allBytesIn = (total == (size_t)contentLen);
    if (allBytesIn && millis() - last > TERMINATOR_TIMEOUT)
    {
      Serial.println("[HTTP] No +HTTPREAD: 0 terminator seen; accepting chunk on byte count");
      break;
    }
    if (!allBytesIn && millis() - last > stallTimeout)
    {
      Serial.printf("[HTTP] Stream stalled at %u/%ld bytes\n", (unsigned)total, contentLen);
      status = RangeReadStatus::Stalled;
      break;
    }

    // Inside a segment: copy raw bytes straight through to the consumer.
    if (segRemain > 0)
    {
      size_t want = segRemain > sizeof(buf) ? sizeof(buf) : segRemain;
      size_t got = SerialGSM.readBytes(buf, want);
      if (got > 0)
      {
        last = millis();
        if (!cb(buf, got, total, (size_t)contentLen))
        {
          status = RangeReadStatus::Aborted;
          break;
        }
        segRemain -= got;
        total += got;
      }
      continue;
    }

    // Between segments: scan for the next "+HTTPREAD: <len>" header.
    if (!SerialGSM.available()) continue;

    char c = SerialGSM.read();
    last = millis();

    if (c != prefix[pPos])
    {
      // Before the first segment the modem sends "OK" and blank lines, so
      // anything goes. After it, only line endings may sit between segments.
      if (sawFirstSegment)
      {
        if (pPos == 0 && (c == '\r' || c == '\n') && gap.length() < 4)
        {
          gap += c;
          continue;
        }
        Serial.printf("[HTTP] Framing lost at %u/%ld bytes (unexpected 0x%02X between segments)\n",
                      (unsigned)total, contentLen, (uint8_t)c);
        status = RangeReadStatus::FramingError;
        break;
      }
      pPos = (c == prefix[0]) ? 1 : 0;
      continue;
    }

    if (++pPos < prefixLen) continue;
    pPos = 0;

    String line;
    unsigned long ls = millis();
    bool gotNL = false;
    while (millis() - ls < HEADER_LINE_TIMEOUT)
    {
      if (!SerialGSM.available()) continue;
      c = SerialGSM.read();
      last = millis();
      if (c == '\n') { gotNL = true; break; }
      line += c;
      if (line.length() > 16) break;   // a real header is "<digits>\r"
    }

    line.trim();
    bool numeric = gotNL && line.length() > 0;
    for (size_t i = 0; i < line.length() && numeric; i++)
      if (!isDigit(line[i])) numeric = false;

    size_t segLen = numeric ? (size_t)line.toInt() : 0;
    if (!numeric || segLen > (size_t)contentLen - total)
    {
      Serial.printf("[HTTP] Framing lost at %u/%ld bytes (bad segment header)\n",
                    (unsigned)total, contentLen);
      status = RangeReadStatus::FramingError;
      break;
    }

    if (sawFirstSegment)
    {
      if (!haveFirstGap)
      {
        firstGap = gap;
        haveFirstGap = true;
      }
      else if (gap != firstGap)
      {
        Serial.printf("[HTTP] Framing lost at %u/%ld bytes (segment separator changed)\n",
                      (unsigned)total, contentLen);
        status = RangeReadStatus::FramingError;
        break;
      }
    }
    gap = "";

    if (segLen == 0)
    {
      if (total == (size_t)contentLen)
      {
        done = true;   // "+HTTPREAD: 0" right after the last byte: clean end
        continue;
      }
      Serial.printf("[HTTP] Modem ended body early at %u/%ld bytes\n", (unsigned)total, contentLen);
      status = RangeReadStatus::Stalled;
      break;
    }

    sawFirstSegment = true;
    segRemain = segLen;
  }

  // Let the modem finish whatever it was still sending for this request
  // (the "+HTTPREAD: 0" terminator on success, the remainder of the body on
  // failure) so it cannot leak into the next command's response.
  drainSerialQuiet(300, 4000);

  receivedOut = total;
  return status;
}


// ==================== OTA Check ====================

// Queries /api/iot/firmware/check. Returns true when the backend is offering a
// newer build, filling in the download URL, version, size and expected digest.
inline bool checkOTAUpdate(String &outUrl, String &outVersion, size_t &outSize, String &outSha256)
{
  if (!gsmReady) return false;

  JsonDocument req;
  req["device_id"] = deviceID;
  req["current_version"] = FW_VERSION;
  req["channel"] = FW_CHANNEL;

  String payload;
  serializeJson(req, payload);

  String response;
  HttpResult res = httpPost(API_FW_CHECK_PATH, payload, &response);
  if (!res.ok || !res.bodyRead)
    return false;

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, response);
  if (err)
  {
    Serial.printf("[OTA] check response unparseable: %s\n", err.c_str());
    return false;
  }

  if (!(doc["update_available"] | false))
    return false;

  outUrl     = String((const char *)(doc["firmware_url"] | ""));
  outVersion = String((const char *)(doc["version"]      | ""));
  outSize    = (size_t)(doc["size"] | 0UL);
  outSha256  = String((const char *)(doc["sha256"]       | ""));

  if (outUrl.length() == 0 || outVersion.length() == 0 || outSize == 0)
  {
    Serial.println("[OTA] Update offered with incomplete details -- ignored");
    return false;
  }

  Serial.printf("[OTA] Update offered: v%s (%u bytes)\n", outVersion.c_str(), (unsigned)outSize);
  return true;
}

inline void reportFirmwareStatus(const String &status, const String &detail)
{
  if (!gsmReady) return;

  JsonDocument doc;
  doc["device_id"] = deviceID;
  doc["current_version"] = FW_VERSION;
  doc["status"] = status;
  doc["detail"] = detail;

  String payload;
  serializeJson(doc, payload);

  httpPost(API_FW_STATUS_PATH, payload, nullptr);
}
