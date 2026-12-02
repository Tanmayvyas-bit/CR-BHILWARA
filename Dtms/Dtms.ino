// Chetrika Rayz DTMS -- 3-phase energy monitor with GSM telemetry and OTA.
//
// Hardware: ESP32 + 4x PZEM-004T v3 on one addressed Modbus bus (UART2),
// SIMCom A7677S modem (UART1), 20x4 I2C LCD.

#define FW_VERSION "2.1.0"

#include <stdarg.h>
#include <esp_system.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <PZEM004Tv30.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

#include "data_types.h"
#include "firmware.h"
#include "device_id.h"
#include "serial_print.h"
#include "simcom_gsm.h"
#include "ota.h"

// ==================== Globals ====================

String deviceID;

HardwareSerial SerialGSM(1);
bool gsmReady = false;
unsigned long lastGSMRetry = 0;

bool otaInProgress = false;
String otaStatus = "";

Preferences prefs;
uint32_t bootCount = 0;

// ==================== PZEM bus (single UART, addressed) ====================

HardwareSerial PZEMSerial(2);

PZEM004Tv30 phaseR(PZEMSerial, 16, 17, 0x01);
PZEM004Tv30 phaseY(PZEMSerial, 16, 17, 0x02);
PZEM004Tv30 phaseB(PZEMSerial, 16, 17, 0x03);
PZEM004Tv30 neutral(PZEMSerial, 16, 17, 0x04);

PZEMData dataR, dataY, dataB, dataN;

PZEM004Tv30 *const meters[4]     = { &phaseR, &phaseY, &phaseB, &neutral };
PZEMData    *const readings[4]   = { &dataR, &dataY, &dataB, &dataN };
const char  *const meterNames[4] = { "R Phase (0x01)", "Y Phase (0x02)", "B Phase (0x03)", "Neutral (0x04)" };

// ==================== LCD ====================

LiquidCrystal_I2C lcd(0x27, 20, 4);

// ==================== Timers ====================

unsigned long lastPzemRead = 0;
unsigned long lastSendAttempt = 0;
unsigned long lastSend = 0;
unsigned long lastCommandPoll = 0;
unsigned long lastHeartbeat = 0;
unsigned long lastOtaCheck = 0;
unsigned long lastGoodContact = 0;
bool everConnected = false;
int lastRejectStatus = 0;   // last 4xx seen from the API, surfaced on the LCD

const unsigned long PZEM_READ_INTERVAL_MS  = 1000;

// Telemetry cadence. This used to be 0, which made the device POST as fast as
// the modem would accept -- several times a second, continuously. Besides the
// cellular data cost it starved the meter reads and the display.
//
// Do not raise this much further without thinking about energy accuracy: the
// backend integrates kWh as (last power sample x elapsed time), so the
// reporting interval is also the integration step.
const unsigned long TELEMETRY_INTERVAL_MS  = 10000;

const unsigned long COMMAND_INTERVAL_MS    = 30000;
const unsigned long GSM_RETRY_INTERVAL_MS  = 30000;
const unsigned long HEARTBEAT_INTERVAL_MS  = 60000;
const unsigned long OTA_CHECK_INTERVAL_MS  = 21600000UL;  // 6 h fallback poll

// Restart if the server has been unreachable this long *after* having been
// reachable at least once since boot. Guarding on everConnected matters: a
// site with no coverage should keep working as a local meter display rather
// than reboot-looping forever.
const unsigned long SELF_HEAL_TIMEOUT_MS   = 900000UL;    // 15 min

// Energy reset offsets (persisted, so a reset survives a power cycle)
float energyOffsetR = 0;
float energyOffsetY = 0;
float energyOffsetB = 0;

// ==================== Meter Reading ====================

void readMeter(PZEM004Tv30 &meter, PZEMData &d)
{
  float v = meter.voltage();

  if (isnan(v) || v <= 0)
  {
    d.voltage = d.current = d.power = d.energy = d.frequency = d.pf = 0;
    d.valid = false;
    return;
  }

  d.voltage   = v;
  d.current   = safeValue(meter.current()) * CT_RATIO;
  d.power     = safeValue(meter.power()) * CT_RATIO;
  d.energy    = safeValue(meter.energy()) * CT_RATIO;
  d.frequency = safeValue(meter.frequency());
  d.pf        = safeValue(meter.pf());
  d.valid     = true;
}

void readAllMeters()
{
  for (uint8_t i = 0; i < 4; i++)
    readMeter(*meters[i], *readings[i]);
}

// ==================== Address Commissioning ====================

void setMeterAddress(uint8_t newAddr)
{
  Serial.printf("[ADDR] Programming connected PZEM to 0x%02X...\n", newAddr);
  Serial.println("[ADDR] Make sure ONLY ONE meter is connected to the bus!");

  static PZEM004Tv30 anyMeter(PZEMSerial, 16, 17);

  if (anyMeter.setAddress(newAddr))
    Serial.println("[ADDR] Success! Label the meter, then connect the next one.");
  else
    Serial.println("[ADDR] Failed -- check wiring (single meter, RX/TX, mains power).");
}

// ==================== Persistence ====================

void loadPersistentState()
{
  prefs.begin("dtms", false);

  bootCount = prefs.getUInt("boots", 0) + 1;
  prefs.putUInt("boots", bootCount);

  energyOffsetR = prefs.getFloat("eoffR", 0.0f);
  energyOffsetY = prefs.getFloat("eoffY", 0.0f);
  energyOffsetB = prefs.getFloat("eoffB", 0.0f);
}

void saveEnergyOffsets()
{
  prefs.putFloat("eoffR", energyOffsetR);
  prefs.putFloat("eoffY", energyOffsetY);
  prefs.putFloat("eoffB", energyOffsetB);
}

const char *resetReasonName()
{
  switch (esp_reset_reason())
  {
    case ESP_RST_POWERON:   return "power_on";
    case ESP_RST_EXT:       return "external";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "int_wdt";
    case ESP_RST_TASK_WDT:  return "task_wdt";
    case ESP_RST_WDT:       return "other_wdt";
    case ESP_RST_DEEPSLEEP: return "deep_sleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_SDIO:      return "sdio";
    default:                return "unknown";
  }
}

// ==================== LCD Display ====================

void initLCD()
{
  lcd.init();
  lcd.backlight();
  lcd.clear();
}

// Writes one space-padded 20-column line. Padding to full width means stale
// characters from a longer previous value are always overwritten, so the
// display never needs a flicker-inducing clear() between frames.
//
// The format attribute makes the compiler check these format strings the same
// way it checks printf, which is worth having on a display whose output nobody
// reads in CI.
__attribute__((format(printf, 2, 3)))
void lcdLine(uint8_t row, const char *fmt, ...)
{
  char line[21];

  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);

  size_t n = strlen(line);
  while (n < 20) line[n++] = ' ';
  line[20] = '\0';

  lcd.setCursor(0, row);
  lcd.print(line);
}

void lcdPhaseLine(uint8_t row, const char *label, const PZEMData &d)
{
  if (!d.valid)
    lcdLine(row, "%s: no meter", label);
  else
    lcdLine(row, "%s:%.0fV %.2fA %.0fW", label, d.voltage, d.current, d.power);
}

void updateLCD()
{
  static unsigned long lastLCD = 0;
  static unsigned long lastLCDPage = 0;
  static int lcdPage = 0;

  unsigned long now = millis();
  if (now - lastLCD < 500) return;
  lastLCD = now;

  if (now - lastLCDPage >= 5000)
  {
    lcdPage = (lcdPage + 1) % 2;
    lastLCDPage = now;
  }

  bool apiOk = (lastSend > 0) && (now - lastSend < (TELEMETRY_INTERVAL_MS * 3));

  if (lcdPage == 0)
  {
    float pTot = (dataR.valid ? dataR.power : 0)
               + (dataY.valid ? dataY.power : 0)
               + (dataB.valid ? dataB.power : 0);

    lcdPhaseLine(0, "R", dataR);
    lcdPhaseLine(1, "Y", dataY);
    lcdPhaseLine(2, "B", dataB);
    lcdLine(3, "N:%.2fA Tot:%.0fW", dataN.valid ? dataN.current : 0.0f, pTot);
  }
  else
  {
    lcdLine(0, "ID:%s", deviceID.c_str());

    // A server that is reachable but rejecting the payload looks identical to
    // a dead link unless the status code is shown, so show it.
    if (lastRejectStatus)
      lcdLine(1, "GSM:%s API:ERR%d", gsmReady ? "OK" : "--", lastRejectStatus);
    else
      lcdLine(1, "GSM:%s API:%s", gsmReady ? "OK" : "--", apiOk ? "OK" : "--");

    lcdLine(2, "FW:%s %s", FW_VERSION, FW_CHANNEL);
    lcdLine(3, "Up:%lum Boot:%lu",
            (unsigned long)(millis() / 60000UL), (unsigned long)bootCount);
  }
}

// Progress display during the blocking OTA download, wired into ota.h via the
// otaProgressCb hook so the operator can see the device is alive.
void otaLcdProgress(int pct, const char *phase)
{
  char bar[19];
  int filled = (pct * 18) / 100;
  for (int i = 0; i < 18; i++) bar[i] = (i < filled) ? '#' : '.';
  bar[18] = '\0';

  lcdLine(0, "FIRMWARE UPDATE");
  lcdLine(1, "%s %d%%", phase, pct);
  lcdLine(2, "%s", bar);
  lcdLine(3, "Do NOT power off");
}

OtaProgressFn otaProgressCb = otaLcdProgress;

// ==================== Network outcome bookkeeping ====================

void noteServerContact()
{
  lastGoodContact = millis();
  everConnected = true;
}

// Decides what a failed request means for the modem.
//
// A 4xx says the request reached the server and was understood well enough to
// be rejected, so the radio link is healthy and must not be torn down. The old
// behaviour of clearing gsmReady on any failure turned a persistent rejection
// -- a stale API key, or a CT reading that trips the backend's 200 A sanity
// limit -- into a reject/reinit loop in which the heartbeat, command poll and
// OTA fallback never ran, leaving no way to recover the device remotely.
void handleRequestFailure(const char *what, const HttpResult &res)
{
  if (res.status >= 400 && res.status < 500)
  {
    lastRejectStatus = res.status;
    Serial.printf("[MAIN] %s rejected by server (HTTP %d) -- link is up, not reinitialising GSM\n",
                  what, res.status);
    noteServerContact();
    return;
  }

  Serial.printf("[MAIN] %s failed (transport) -- reinit GSM\n", what);
  gsmReady = false;
  lastGSMRetry = millis();
}

// ==================== Heartbeat ====================

void sendHeartbeat()
{
  if (!gsmReady) return;

  JsonDocument doc;
  doc["device_id"]      = deviceID;
  doc["fw_version"]     = FW_VERSION;
  doc["wifi_status"]    = gsmReady ? "connected" : "disconnected";
  doc["free_heap"]      = ESP.getFreeHeap();
  doc["uptime"]         = millis() / 1000;
  doc["rssi"]           = gsmSignalDbm();
  doc["restart_reason"] = resetReasonName();
  doc["boot_count"]     = bootCount;

  String payload;
  serializeJson(doc, payload);

  HttpResult res = httpPost(API_HEARTBEAT_PATH, payload, nullptr);
  if (res.ok)
  {
    Serial.println("[MAIN] Heartbeat sent");
    lastRejectStatus = 0;
    noteServerContact();
  }
  else
  {
    handleRequestFailure("Heartbeat", res);
  }
}

// ==================== Command Handling ====================

// Closes the loop on a command so the dashboard stops showing it as merely
// "delivered". Only commands that arrive via GET /api/commands carry an id;
// the inline OTA offer on /api/data does not, and cannot be acknowledged.
void reportCommandResult(const String &commandId, bool executed, const String &detail)
{
  if (commandId.length() == 0 || !gsmReady) return;

  JsonDocument doc;
  doc["status"] = executed ? "executed" : "failed";
  doc["result"] = detail;

  String body;
  serializeJson(doc, body);

  String path = String(API_COMMANDS_PATH) + "/" + commandId + "/result?api_key=" DEVICE_API_KEY;

  if (!httpPost(path, body, nullptr).ok)
    Serial.println("[CMD] Could not report result for command " + commandId);
}

void rebootForOTA()
{
  lcdLine(0, "UPDATE COMPLETE");
  lcdLine(1, "Rebooting...");
  lcdLine(2, " ");
  lcdLine(3, " ");
  Serial.println("[OTA] Rebooting into the new image");
  delay(OTA_REBOOT_DELAY_MS);
  ESP.restart();
}

// Zeroes the reported energy on both sides. Returns true if the server-side
// counters were reset too.
//
// An unresponsive meter keeps its existing offset rather than having it set to
// zero: overwriting it with the meter's zeroed reading would make the full
// lifetime total reappear the moment that meter came back.
bool resetEnergyCounters()
{
  if (dataR.valid) energyOffsetR = dataR.energy;
  if (dataY.valid) energyOffsetY = dataY.energy;
  if (dataB.valid) energyOffsetB = dataB.energy;
  saveEnergyOffsets();

  Serial.println("[CMD] Local energy offsets updated and saved to NVS");

  // The backend keeps its own kWh integral and ignores the e1..e3 the device
  // sends, so clearing the local offset alone would leave the dashboard
  // counting from its old total.
  JsonDocument doc;
  doc["device_id"] = deviceID;

  String body;
  serializeJson(doc, body);

  bool serverReset = httpPost(API_RESET_ENERGY_PATH, body, nullptr).ok;
  Serial.println(serverReset ? "[CMD] Server-side counters reset"
                             : "[CMD] Server-side reset call FAILED -- dashboard total will not reset");
  return serverReset;
}

// POST /api/data consumes any pending `ota` command and answers with a flat
// object instead of the {"command":{...}} envelope used by the command poll:
//
//   {"received":true,"firmware_url":...,"version":...,"size":...,"sha256":...}
//
// Because telemetry runs far more often than the command poll, an OTA pushed
// from the dashboard almost always arrives in this shape. The previous
// firmware only looked for the envelope, so those updates were silently
// dropped and the command was already marked delivered -- remote OTA
// effectively never fired.
void handleInlineOtaOffer(JsonDocument &doc)
{
  const char *url = doc["firmware_url"] | "";
  if (url[0] == '\0') return;

  String version = String((const char *)(doc["version"] | ""));
  String sha256  = String((const char *)(doc["sha256"]  | ""));
  size_t size    = (size_t)(doc["size"] | 0UL);

  if (version.length() == 0 || size == 0)
  {
    Serial.println("[CMD] Inline OTA offer incomplete -- ignored");
    return;
  }

  Serial.printf("[CMD] OTA offered on telemetry ack: v%s (%u bytes)\n",
                version.c_str(), (unsigned)size);

  bool staged = performOTA(String(url), version, size, sha256);

  // A download can take far longer than the self-heal window, and it is itself
  // proof the server is reachable, so the stall timer is refreshed either way.
  noteServerContact();

  if (staged) rebootForOTA();
}

void handleCommand(JsonDocument &doc)
{
  if (doc["command"].isNull())
  {
    handleInlineOtaOffer(doc);
    return;
  }

  const char *cmdType = doc["command"]["type"];
  if (!cmdType) return;

  const String id = String((const char *)(doc["command"]["id"] | ""));

  Serial.printf("[CMD] Received: %s (id %s)\n", cmdType, id.length() ? id.c_str() : "-");

  if (strcmp(cmdType, "restart") == 0)
  {
    reportCommandResult(id, true, "restarting");
    Serial.println("[CMD] Restarting...");
    delay(500);
    ESP.restart();
  }
  else if (strcmp(cmdType, "ota") == 0)
  {
    const char *fwUrl   = doc["command"]["params"]["firmware_url"] | "";
    const char *version = doc["command"]["params"]["version"]      | "";
    const char *sha256  = doc["command"]["params"]["sha256"]       | "";
    size_t size         = (size_t)(doc["command"]["params"]["size"] | 0UL);

    if (fwUrl[0] == '\0' || version[0] == '\0' || size == 0)
    {
      Serial.println("[CMD] OTA params incomplete -- push a firmware version first");
      reportCommandResult(id, false, "ota params incomplete");
      return;
    }

    Serial.printf("[CMD] OTA: v%s (%u bytes)\n", version, (unsigned)size);

    bool staged = performOTA(String(fwUrl), String(version), size, String(sha256));
    noteServerContact();

    if (staged)
    {
      reportCommandResult(id, true, "flashed v" + String(version));
      rebootForOTA();
    }
    else
    {
      reportCommandResult(id, false, otaStatus.length() ? otaStatus : "ota failed");
    }
  }
  else if (strcmp(cmdType, "reset_energy") == 0)
  {
    // Reported as failed when only half the job got done: the device stops
    // counting but the dashboard total does not, and silently acknowledging
    // that as success is how the two drift apart unnoticed.
    bool serverReset = resetEnergyCounters();
    reportCommandResult(id, serverReset,
                        serverReset ? "energy reset (device + server)"
                                    : "device reset, but server counters did not reset");
  }
  else if (strcmp(cmdType, "clear_logs") == 0)
  {
    lastSend = 0;
    Serial.println("[CMD] Local counters cleared");
    reportCommandResult(id, true, "cleared");
  }
  else if (strcmp(cmdType, "sync_time") == 0)
  {
    String netTime = gsmNetworkTime();
    if (netTime.length())
    {
      Serial.println("[CMD] Network time: " + netTime);
      reportCommandResult(id, true, netTime);
    }
    else
    {
      reportCommandResult(id, false, "modem has no network time");
    }
  }
  else
  {
    // swap_phase / clear_fault / set_switch_delay are phase-swapper commands.
    // Acknowledging them as failed is what stops them sitting at "delivered"
    // forever and makes the mis-targeting visible on the dashboard.
    Serial.printf("[CMD] '%s' is not supported on DTMS\n", cmdType);
    reportCommandResult(id, false, String("unsupported on DTMS: ") + cmdType);
  }
}

// ==================== Telemetry ====================

void sendTelemetry()
{
  if (!gsmReady) return;

  // A meter that did not answer reports null rather than a plausible-looking
  // zero. Today's backend coalesces null to 0 on write, so this changes
  // nothing in storage yet; it is here because the alternative is actively
  // lying about a dead meter, and the serial dump and LCD do act on the flag.
#define FMT(ok, v, p) ((ok) ? String((v), (p)) : String("null"))

  float rE1 = dataR.valid ? max(0.0f, dataR.energy - energyOffsetR) : 0.0f;
  float rE2 = dataY.valid ? max(0.0f, dataY.energy - energyOffsetY) : 0.0f;
  float rE3 = dataB.valid ? max(0.0f, dataB.energy - energyOffsetB) : 0.0f;

  // Reserved up front: without this, ~25 successive += operations reallocate
  // and copy the buffer repeatedly, which fragments the heap over days of
  // uptime. Built by hand rather than with ArduinoJson to keep decimal places
  // (and therefore payload size over cellular) under explicit control.
  String payload;
  payload.reserve(640);

  payload += "{";
  payload += "\"device_id\":\"" + deviceID + "\",";
  payload += "\"fw_version\":\"" FW_VERSION "\",";
  payload += "\"cmd\":1,";
  payload += "\"v1\":"  + FMT(dataR.valid, dataR.voltage, 2) + ",";
  payload += "\"i1\":"  + FMT(dataR.valid, dataR.current, 3) + ",";
  payload += "\"p1\":"  + FMT(dataR.valid, dataR.power, 2) + ",";
  payload += "\"e1\":"  + FMT(dataR.valid, rE1, 2) + ",";
  payload += "\"f1\":"  + FMT(dataR.valid, dataR.frequency, 2) + ",";
  payload += "\"pf1\":" + FMT(dataR.valid, dataR.pf, 3) + ",";
  payload += "\"v2\":"  + FMT(dataY.valid, dataY.voltage, 2) + ",";
  payload += "\"i2\":"  + FMT(dataY.valid, dataY.current, 3) + ",";
  payload += "\"p2\":"  + FMT(dataY.valid, dataY.power, 2) + ",";
  payload += "\"e2\":"  + FMT(dataY.valid, rE2, 2) + ",";
  payload += "\"f2\":"  + FMT(dataY.valid, dataY.frequency, 2) + ",";
  payload += "\"pf2\":" + FMT(dataY.valid, dataY.pf, 3) + ",";
  payload += "\"v3\":"  + FMT(dataB.valid, dataB.voltage, 2) + ",";
  payload += "\"i3\":"  + FMT(dataB.valid, dataB.current, 3) + ",";
  payload += "\"p3\":"  + FMT(dataB.valid, dataB.power, 2) + ",";
  payload += "\"e3\":"  + FMT(dataB.valid, rE3, 2) + ",";
  payload += "\"f3\":"  + FMT(dataB.valid, dataB.frequency, 2) + ",";
  payload += "\"pf3\":" + FMT(dataB.valid, dataB.pf, 3) + ",";
  payload += "\"i_n\":" + FMT(dataN.valid, dataN.current, 3);
  payload += "}";

#undef FMT

  String response;
  HttpResult res = httpPost(API_DATA_PATH, payload, &response);

  if (!res.ok)
  {
    handleRequestFailure("Telemetry", res);
    return;
  }

  Serial.println("[MAIN] Data sent OK");
  lastSend = millis();
  lastRejectStatus = 0;
  noteServerContact();

  // The reply can carry an OTA offer, so a body we could not read may mean a
  // queued command was consumed and lost. Worth saying out loud.
  if (!res.bodyRead)
  {
    Serial.println("[MAIN] Telemetry stored but reply unreadable -- an OTA offer may have been lost");
    return;
  }

  JsonDocument doc;
  if (deserializeJson(doc, response) == DeserializationError::Ok)
    handleCommand(doc);
}

// ==================== Command Polling ====================

void pollCommands()
{
  if (!gsmReady) return;

  String endpoint = String(API_COMMANDS_PATH) + "/" + deviceID
    + "?device_id=" + deviceID
    + "&api_key=" DEVICE_API_KEY;

  String response;
  HttpResult res = httpGet(endpoint, &response);

  if (!res.ok)
  {
    handleRequestFailure("Command poll", res);
    return;
  }

  lastRejectStatus = 0;
  noteServerContact();

  // The poll is destructive server-side: it flips the command to 'delivered'
  // before replying. If the reply never made it out of the modem buffer, that
  // command is gone and will not be offered again.
  if (!res.bodyRead)
  {
    Serial.println("[CMD] Poll succeeded but reply unreadable -- a queued command was lost");
    return;
  }

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, response);
  if (err)
  {
    Serial.printf("[CMD] JSON parse failed: %s\n", err.c_str());
    return;
  }

  handleCommand(doc);
}

// ==================== Self-heal ====================

void selfHealCheck(unsigned long now)
{
  if (otaInProgress) return;
  if (!everConnected) return;
  if (now - lastGoodContact < SELF_HEAL_TIMEOUT_MS) return;

  Serial.printf("[MAIN] No server contact for %lu min -- restarting to recover\n",
                SELF_HEAL_TIMEOUT_MS / 60000UL);

  lcdLine(0, "NO SERVER CONTACT");
  lcdLine(1, "Restarting...");
  delay(2000);
  ESP.restart();
}

// ==================== Serial Commands ====================

void printStatus()
{
  Serial.println();
  Serial.println("========== DTMS STATUS ==========");
  Serial.println("Device ID : " + deviceID);
  Serial.println("FW        : " FW_VERSION " (" FW_CHANNEL ")");
  Serial.println("API       : " + String(API_SERVER));
  Serial.printf("GSM       : %s", gsmReady ? "CONNECTED" : "DISCONNECTED");
  if (gsmReady) Serial.printf(" (%d dBm)", gsmSignalDbm());
  Serial.println();
  Serial.printf("Boot count: %lu (last reset: %s)\n",
                (unsigned long)bootCount, resetReasonName());
  Serial.printf("Uptime    : %lu s\n", millis() / 1000UL);
  Serial.printf("Free heap : %u bytes\n", ESP.getFreeHeap());

  Serial.print("Last send : ");
  if (lastSend) Serial.printf("%lu s ago\n", (millis() - lastSend) / 1000UL);
  else          Serial.println("never");

  Serial.printf("E offsets : R=%.2f Y=%.2f B=%.2f kWh\n",
                energyOffsetR, energyOffsetY, energyOffsetB);

  for (uint8_t i = 0; i < 4; i++)
  {
    if (readings[i]->valid)
      printData(meterNames[i], *readings[i]);
    else
      Serial.println(String("\n") + meterNames[i] + "\n  NO RESPONSE");
  }
  Serial.println("=================================");
}

void printHelp()
{
  Serial.println();
  Serial.println("===== DTMS COMMANDS =====");
  Serial.println("S  = Full status dump");
  Serial.println("T  = Send telemetry now");
  Serial.println("O  = Check for firmware update now");
  Serial.println("G  = Re-initialise the GSM modem");
  Serial.println("RY = Reset energy counters (device + server)");
  Serial.println("A1 = Set meter address 0x01 (R phase)");
  Serial.println("A2 = Set meter address 0x02 (Y phase)");
  Serial.println("A3 = Set meter address 0x03 (B phase)");
  Serial.println("A4 = Set meter address 0x04 (Neutral)");
  Serial.println("     (connect ONE meter at a time!)");
  Serial.println("H  = Help");
  Serial.println("=========================");
}

void handleSerial()
{
  if (!Serial.available())
    return;

  char cmd = toupper(Serial.read());

  switch (cmd)
  {
  case 'A':
  {
    delay(50);
    char d = Serial.available() ? Serial.read() : 0;
    if (d >= '1' && d <= '4')
      setMeterAddress(d - '0');
    else
      Serial.println("Usage: A1..A4 (program the single connected meter)");
    break;
  }
  case 'R':
  {
    // Confirmation required: this also zeroes the server-side counters.
    delay(50);
    char d = Serial.available() ? toupper(Serial.read()) : 0;
    if (d == 'Y')
    {
      resetEnergyCounters();
    }
    else
    {
      Serial.println("Energy reset cancelled. Type RY to confirm.");
    }
    break;
  }
  case 'T':
    Serial.println("Sending telemetry...");
    sendTelemetry();
    break;
  case 'O':
  {
    Serial.println("Checking for firmware update...");
    bool staged = checkForOTAUpdate();
    noteServerContact();
    if (staged) rebootForOTA();
    else Serial.println("No update installed.");
    break;
  }
  case 'G':
    Serial.println("Re-initialising GSM...");
    gsmReady = initGSM();
    Serial.println(gsmReady ? "GSM ready." : "GSM failed.");
    break;
  case 'S':
    printStatus();
    break;
  case 'H':
    printHelp();
    break;
  }

  while (Serial.available())
    Serial.read();
}

// ==================== Setup ====================

void setup()
{
  Serial.begin(115200);

  deviceID = getDeviceID();
  loadPersistentState();
  setupOTA();

  Serial.println("==============================");
  Serial.println("Chetrika Rayz DTMS");
  Serial.println("Device ID : " + deviceID);
  Serial.println("FW Version: " FW_VERSION);
  Serial.println("API       : " + String(API_SERVER));
  Serial.printf("Boot      : #%lu (%s)\n", (unsigned long)bootCount, resetReasonName());
  Serial.println("==============================");
  Serial.println("Type H for serial commands");

  Wire.begin();
  Wire.setClock(100000);
  initLCD();

  lcdLine(0, "Chetrika Rayz DTMS");
  lcdLine(1, "FW %s", FW_VERSION);
  lcdLine(2, "ID:%s", deviceID.c_str());
  lcdLine(3, "Reading meters...");

  PZEMSerial.begin(9600, SERIAL_8N1, 16, 17);

  // Meters are read before the modem is brought up: GSM init can block for
  // the better part of a minute, and showing live readings during that wait
  // tells the installer the CT wiring is right without waiting for the cloud.
  readAllMeters();
  lastPzemRead = millis();

  lcdLine(3, "Starting modem...");

  SerialGSM.setRxBufferSize(16384);
  SerialGSM.begin(921600, SERIAL_8N1, GSM_RX, GSM_TX);

  gsmReady = initGSM();
  Serial.println(gsmReady ? "[MAIN] GSM Ready!" : "[MAIN] GSM Failed!");

  // Start the stall timers only now, so a slow modem bring-up is not counted
  // against the self-heal timeout.
  unsigned long now = millis();
  lastGoodContact = now;
  lastGSMRetry    = now;
  lastOtaCheck    = now;

  lcdLine(3, gsmReady ? "GSM ready" : "GSM failed");
}

// ==================== Loop ====================

void loop()
{
  unsigned long now = millis();

  handleSerial();

  if (now - lastPzemRead >= PZEM_READ_INTERVAL_MS)
  {
    lastPzemRead = now;
    readAllMeters();
  }

  updateLCD();

  // Modem recovery takes priority over everything that needs the network.
  if (!gsmReady)
  {
    if (now - lastGSMRetry >= GSM_RETRY_INTERVAL_MS)
    {
      lastGSMRetry = now;
      Serial.println("[MAIN] Retrying GSM init...");
      gsmReady = initGSM();
    }
    selfHealCheck(now);
    return;
  }

  // At most one HTTP transaction per pass. The modem serialises them anyway,
  // and firing telemetry, a command poll and a heartbeat back to back (each
  // able to block for up to a minute) stalls the meter reads and the display.
  //
  // Every timer is stamped on completion rather than before the call. Stamping
  // beforehand means a round trip slower than its own interval leaves the task
  // permanently due, so the branches below it never get a turn -- which would
  // starve exactly the command poll that delivers restart and reset_energy.
  if (now - lastSendAttempt >= TELEMETRY_INTERVAL_MS)
  {
    sendTelemetry();
    lastSendAttempt = millis();
  }
  else if (now - lastCommandPoll >= COMMAND_INTERVAL_MS)
  {
    pollCommands();
    lastCommandPoll = millis();
  }
  else if (now - lastHeartbeat >= HEARTBEAT_INTERVAL_MS)
  {
    sendHeartbeat();
    lastHeartbeat = millis();
  }
  else if (now - lastOtaCheck >= OTA_CHECK_INTERVAL_MS)
  {
    // Fallback path: catches an update if the device was offline when the
    // dashboard pushed the command and the command was consumed meanwhile.
    bool staged = checkForOTAUpdate();
    lastOtaCheck = millis();
    noteServerContact();
    if (staged) rebootForOTA();
  }

  selfHealCheck(millis());
}
