#pragma once

#include <functional>
#include <HardwareSerial.h>
#include <ArduinoJson.h>
#include "firmware.h"
#include "device_id.h"

#define GSM_RX 27
#define GSM_TX 26

extern HardwareSerial SerialGSM;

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

inline bool initGSM()
{
  Serial.println("[GSM] Initializing A7677S...");
  delay(500);

  {
    const int baudTable[] = { 921600, 115200 };
    int activeBaud = 0;

    for (int b = 0; b < 2; b++)
    {
      if (b > 0)
      {
        Serial.printf("[GSM] Retrying at %d baud...\n", baudTable[b]);
        SerialGSM.end(); delay(100);
        SerialGSM.begin(baudTable[b], SERIAL_8N1, GSM_RX, GSM_TX);
        delay(200);
      }
      while (SerialGSM.available()) SerialGSM.read();
      for (int i = 0; i < 3; i++)
      {
        SerialGSM.println("AT");
        String r;
        unsigned long t = millis();
        while (millis() - t < 2000)
        {
          while (SerialGSM.available())
          {
            char c = SerialGSM.read(); r += c;
          }
        }
        if (r.indexOf("OK") >= 0) { activeBaud = baudTable[b]; goto baud_found; }
        delay(500);
      }
    }
    Serial.println("[GSM] Module not responding!");
    return false;

baud_found:
    Serial.printf("[GSM] Module found at %d baud\n", activeBaud);
    if (activeBaud == 115200)
    {
      sendAT("AT+IPREX=921600", 1000);
      delay(100); SerialGSM.flush(); SerialGSM.end(); delay(100);
      SerialGSM.begin(921600, SERIAL_8N1, GSM_RX, GSM_TX);
      delay(200);
      Serial.println("[GSM] Upgraded to 921600 baud");
    }
    while (SerialGSM.available()) SerialGSM.read();
  }

  SerialGSM.println("AT+CPIN?");
  {
    String cpinResp;
    unsigned long t = millis();
    while (millis() - t < 5000)
    {
      while (SerialGSM.available())
      {
        char c = SerialGSM.read();
        cpinResp += c;
      }
    }
    if (cpinResp.indexOf("+CPIN: READY") < 0)
    {
      Serial.println("[GSM] No SIM detected!");
      return false;
    }
  }

  sendAT("ATE0");

  Serial.println("[GSM] Checking network...");
  for (int r = 0; r < 20; r++)
  {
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

  sendAT("AT+CGDCONT=1,\"IP\",\"" GSM_APN "\"", 3000);
  sendAT("AT+CGATT=1", 5000);

  Serial.println("[GSM] Activating PDP context...");
  for (int r = 0; r < 5; r++)
  {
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
  while (millis() - start < timeout)
  {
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

// Pulls a small text response body out of the modem buffer via AT+HTTPREAD.
inline bool readHttpBody(String *responseBody, long bodyLen)
{
  if (responseBody == nullptr) return true;

  long want = (bodyLen > 0) ? bodyLen : 4096;
  if (want > 4096) want = 4096;

  String readResp = httpCmd("AT+HTTPREAD=0," + String(want), 3000, false);
  int rIdx = readResp.indexOf("+HTTPREAD:");
  if (rIdx < 0) return false;

  int nl = readResp.indexOf("\r\n", rIdx);
  if (nl < 0) return false;

  int endIdx = readResp.indexOf("\r\n+HTTPREAD: 0", nl + 2);
  int okIdx = readResp.indexOf("\r\nOK\r\n", nl + 2);
  int cut = -1;
  if (endIdx >= 0 && okIdx >= 0) cut = (endIdx < okIdx) ? endIdx : okIdx;
  else if (endIdx >= 0) cut = endIdx;
  else if (okIdx >= 0) cut = okIdx;
  if (cut < 0) return false;

  *responseBody = readResp.substring(nl + 2, cut);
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
// Issues a GET and feeds the response body to a callback without buffering it
// in a String. The modem answers AT+HTTPREAD with multi-segment framing --
// "+HTTPREAD: <len>\r\n<raw bytes>" repeated and closed by "+HTTPREAD: 0" --
// so segment headers have to be picked out of the byte stream as it arrives.
//
// Returns the number of body bytes handed to the callback, or -1 when the
// request itself failed. A short return means the transfer stalled midway; the
// caller decides whether to retry that range or give up.

typedef std::function<bool(uint8_t *data, size_t len, size_t totalWritten, size_t totalSize)> StreamCallback;

// Issues a GET against an ALREADY-ESTABLISHED HTTP session (see
// httpSetupSession()) and streams the response body to `cb`.
//
// Return value:
//   >= 0  bytes delivered to `cb` for this call.
//   -1    the request itself never got off the ground (URL rejected, no
//         HTTPACTION response, or the server reported an error).
//
// `cleanExitOut`, if non-null, distinguishes two very different reasons a
// short read can happen:
//   true  the response ended on its own terms -- every declared byte arrived
//         (total reached contentLen), or the modem's own "+HTTPREAD: 0"
//         terminator was seen. The modem's internal buffer for this GET is
//         now empty; the session is safe to reuse immediately for the next
//         chunk.
//   false we gave up (a stall, a malformed segment header, a header-line
//         timeout) while the modem may still have been mid-flight on bytes
//         it already committed to sending for THIS request. The caller
//         should not trust the session for a new, non-overlapping request
//         before rebuilding it -- on hardware, not rebuilding here is what
//         let an abandoned request's tail cross-contaminate the next one
//         and corrupt the image despite the total byte count coming out
//         right at the end.
inline long gsmHttpReadRange(const String &url, StreamCallback cb,
                             unsigned long actionTimeout = 120000,
                             unsigned long stallTimeout = 30000,
                             bool *cleanExitOut = nullptr)
{
  if (cleanExitOut) *cleanExitOut = false;
  if (!gsmReady) return -1;

  if (httpCmd("AT+HTTPPARA=\"URL\",\"" + url + "\"", 1000).indexOf("ERROR") >= 0)
  {
    Serial.println("[HTTP] Download URL rejected by modem");
    return -1;
  }
  httpCmd("AT+HTTPPARA=\"CONTENT\",\"application/octet-stream\"", 200);

  int code = 0;
  long contentLen = 0;
  if (!parseHttpAction(httpActionCmd(0, actionTimeout), code, contentLen))
  {
    Serial.println("[HTTP] Download: no HTTPACTION response");
    return -1;
  }

  // 206 Partial Content is the expected reply to a ranged request.
  if ((code != 200 && code != 206) || contentLen <= 0)
  {
    Serial.printf("[HTTP] Download rejected: code=%d len=%ld\n", code, contentLen);
    return -1;
  }

  drainSerial();
  SerialGSM.print("AT+HTTPREAD=");
  SerialGSM.println(contentLen);

  const char prefix[] = "+HTTPREAD: ";
  const size_t prefixLen = sizeof(prefix) - 1;
  const unsigned long HEADER_LINE_TIMEOUT = 5000;

  uint8_t buf[1024];
  size_t total = 0;
  size_t pPos = 0;
  size_t segRemain = 0;
  bool moreSegments = true;
  bool cleanExit = true;   // flipped false at every give-up path below
  unsigned long last = millis();

  while (total < (size_t)contentLen && moreSegments)
  {
    if (millis() - last > stallTimeout)
    {
      Serial.printf("[HTTP] Stream stalled at %u/%ld bytes\n", (unsigned)total, contentLen);
      cleanExit = false;
      break;
    }

    // Inside a segment: pass raw bytes straight through to the consumer.
    if (segRemain > 0)
    {
      size_t want = segRemain > sizeof(buf) ? sizeof(buf) : segRemain;
      size_t got = SerialGSM.readBytes(buf, want);
      if (got > 0)
      {
        last = millis();
        if (!cb(buf, got, total, (size_t)contentLen))
        {
          Serial.println("[HTTP] Download aborted by consumer");
          drainSerialQuiet(400, 4000);
          return (long)total;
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
      ls = millis();
      if (c == '\n') { gotNL = true; break; }
      line += c;
    }
    if (!gotNL)
    {
      Serial.println("[HTTP] Segment header timed out");
      cleanExit = false;
      break;
    }

    int comma = line.indexOf(',');
    String ns = (comma >= 0) ? line.substring(0, comma) : line;
    ns.trim();

    bool numeric = ns.length() > 0;
    for (size_t i = 0; i < ns.length() && numeric; i++)
      if (!isDigit(ns[i])) numeric = false;
    if (!numeric)
    {
      Serial.println("[HTTP] Malformed segment header: " + ns);
      cleanExit = false;
      break;
    }

    size_t segLen = (size_t)ns.toInt();
    if (segLen == 0) moreSegments = false;   // "+HTTPREAD: 0" terminator
    else segRemain = segLen;
  }

  // Whether this call reached its natural end (contentLen satisfied, or the
  // modem's own "+HTTPREAD: 0" terminator) or gave up early on a stall or a
  // malformed header, the modem may still be mid-flight on bytes it already
  // committed to sending for this request. Wait for real silence rather than
  // the old single-shot "OK\r\n" text match, so none of that spillover is
  // still sitting in the RX buffer when the caller's next AT command or the
  // next ranged request starts reading.
  drainSerialQuiet(400, 4000);
  if (cleanExitOut) *cleanExitOut = cleanExit;
  return (long)total;
}

// One-shot convenience wrapper: establishes a fresh session, reads once, and
// leaves the session as-is afterward. Nothing in this firmware currently
// needs this -- OTA downloads reuse one session across many chunks via
// gsmHttpReadRange() directly -- but it is kept as the obvious single-call
// entry point for any future caller that just wants one ranged read.
inline long gsmHttpGetBody(const String &url, StreamCallback cb,
                           unsigned long actionTimeout = 120000,
                           unsigned long stallTimeout = 30000)
{
  if (!httpSetupSession()) return -1;
  return gsmHttpReadRange(url, cb, actionTimeout, stallTimeout);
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
