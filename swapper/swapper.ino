// ============================================================
// CHETRIKA RAYZ PHASE SWAPPER
// ============================================================
// Connects a load to one of three phases (R, Y, B) through contactors,
// verifies each contactor's feedback, reads the output with a PZEM-004T,
// and is controlled from the website over a SIMCom A7677S modem.
//
// Safety:
//   - Break-before-make, with a configurable all-off delay
//   - Only one relay output may ever be on
//   - Every contactor's feedback is verified (active LOW)
//   - A new contactor is never closed while another still reads closed
//   - Feedback is monitored between swaps; mismatches are reported as faults
//
// Serial console (115200 baud), type HELP for the command list.
//
// All pins and timing are in firmware.h. simcom_gsm.h, ota.h, watchdog.h and
// device_id.h are shared with the DTMS firmware (see tests/check_shared.sh).
// ============================================================

#include <Arduino.h>
#include <Preferences.h>
#include <PZEM004Tv30.h>
#include <ArduinoJson.h>
#include <esp_system.h>

#include "firmware.h"
#include "device_id.h"
#include "pzem_local.h"
#include "swapper_relay.h"
#include "simcom_gsm.h"
#include "ota.h"

// ==================== Globals ====================

// Used by the shared headers
String deviceID;
HardwareSerial SerialGSM(1);
String gsmAPN = DEFAULT_GSM_APN;
bool gsmReady = false;
unsigned long lastGSMRetry = 0;
bool otaInProgress = false;
String otaStatus = "";

// Relays
char activePhase = 'N';
unsigned long switchDelayMs = DEFAULT_SWITCH_DELAY_MS;

// Meter (on the switched output)
HardwareSerial SerialPZEM_N(2);
PZEM004Tv30 pzemN(SerialPZEM_N, PZEM_RX_PIN, PZEM_TX_PIN);

float voltage = 0;
float current = 0;
float power = 0;
float energy = 0;
float frequency = 0;
float pf = 0;
bool meterValid = false;

// Telemetry reports max(0, energy - energyOffset); reset_energy re-zeros it.
float energyOffset = 0;

uint32_t bootCount = 0;

// Timers
unsigned long lastPZEMRead = 0;
unsigned long lastSendAttempt = 0;
unsigned long lastCommandPoll = 0;
unsigned long lastHeartbeat = 0;
bool telemetryNow = false;     // send telemetry on the next pass (after a change)
int lastRejectStatus = 0;      // last 4xx from the server, shown by STATUS

String serialLine;

void fetchDeviceConfig();

// ==================== Settings ====================

void loadSettings()
{
  Preferences p;
  p.begin("swapper", false);

  gsmAPN = p.getString("apn", DEFAULT_GSM_APN);
  switchDelayMs = p.getULong("delay", DEFAULT_SWITCH_DELAY_MS);
  energyOffset = p.getFloat("eoff", 0.0f);
  bootCount = p.getUInt("boots", 0) + 1;
  p.putUInt("boots", bootCount);

  p.end();

  if (gsmAPN.length() == 0)
    gsmAPN = DEFAULT_GSM_APN;

  if (switchDelayMs < 500 || switchDelayMs > 30000)
    switchDelayMs = DEFAULT_SWITCH_DELAY_MS;
}

void saveAPN()
{
  Preferences p;
  p.begin("swapper", false);
  p.putString("apn", gsmAPN);
  p.end();
}

void saveDelay()
{
  Preferences p;
  p.begin("swapper", false);
  p.putULong("delay", switchDelayMs);
  p.end();
}

void saveEnergyOffset()
{
  Preferences p;
  p.begin("swapper", false);
  p.putFloat("eoff", energyOffset);
  p.end();
}

void savePhase(char phase)
{
  Preferences p;
  p.begin("swapper", false);
  p.putString("lastPhase", String(phase));
  p.end();
}

char loadPhase()
{
  Preferences p;
  p.begin("swapper", true);
  String phase = p.getString("lastPhase", "N");
  p.end();

  // A single-char value is this firmware's own; anything longer is a
  // legacy entry such as "NONE" and simply means all-off.
  if (phase.length() != 1)
    return 'N';

  char c = toupper(phase.charAt(0));
  return (c == 'R' || c == 'Y' || c == 'B') ? c : 'N';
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
    default:                return "unknown";
  }
}

// Phase as the server names it: R, Y, B or NONE.
String phaseKey()
{
  return (activePhase == 'N') ? String("NONE") : String(activePhase);
}

// ==================== Phase command ====================

// Accepts R, Y, B, or OFF/NONE/N/0. Returns false for anything else or if
// the switch fails (the reason is then in faultReason()).
bool executePhaseCommand(const String &phaseText)
{
  String phase = phaseText;
  phase.trim();
  phase.toUpperCase();

  char requested;

  if (phase == "OFF" || phase == "NONE" || phase == "N" || phase == "0")
    requested = 'N';
  else if (phase == "R")
    requested = 'R';
  else if (phase == "Y")
    requested = 'Y';
  else if (phase == "B")
    requested = 'B';
  else
    return false;

  bool ok = switchToPhase(requested);
  printRelayStatus();

  if (ok)
    savePhase(activePhase);

  telemetryNow = true;   // show the new state on the dashboard right away
  return ok;
}

// ==================== Network bookkeeping ====================

// A 4xx means the server answered and rejected the request, so the link is
// up and the modem must not be restarted. Anything else is a link failure.
void handleRequestFailure(const char *what, const HttpResult &res)
{
  if (res.status >= 400 && res.status < 500)
  {
    lastRejectStatus = res.status;
    Serial.printf("[NET] %s rejected by server (HTTP %d) -- link is up\n", what, res.status);
    return;
  }

  Serial.printf("[NET] %s failed (transport) -- restarting modem\n", what);
  gsmReady = false;
  lastGSMRetry = millis();
}

bool startSIM()
{
  Serial.printf("[SIM] Starting A7677S (APN %s)\n", gsmAPN.c_str());
  gsmReady = initGSM();
  Serial.println(gsmReady ? "[SIM] GSM READY" : "[SIM] GSM initialization FAILED");
  return gsmReady;
}

void maintainSIM(unsigned long now)
{
  if (gsmReady) return;

  if (now - lastGSMRetry >= GSM_RETRY_INTERVAL_MS)
  {
    lastGSMRetry = now;
    if (startSIM())
      fetchDeviceConfig();
  }
}

// ==================== Boot config fetch ====================
// The server's view of the switching delay and the phase this device should
// be on, fetched at boot and after the modem recovers.

void fetchDeviceConfig()
{
  if (!gsmReady) return;

  String endpoint = String(API_DEVICE_PHASE_PATH) + "?device_id=" + deviceID
                  + "&api_key=" DEVICE_API_KEY;

  String response;
  HttpResult res = httpGet(endpoint, &response);
  if (!res.ok || !res.bodyRead)
  {
    Serial.println("[CONFIG] Fetch failed");
    if (!res.ok) handleRequestFailure("Config fetch", res);
    return;
  }

  JsonDocument doc;
  if (deserializeJson(doc, response))
  {
    Serial.println("[CONFIG] JSON parse failed");
    return;
  }

  uint32_t delayVal = doc["switch_delay"] | 0;
  if (delayVal >= 500 && delayVal <= 30000 && delayVal != switchDelayMs)
  {
    switchDelayMs = delayVal;
    saveDelay();
    Serial.printf("[CONFIG] Switch delay: %u ms\n", (unsigned)switchDelayMs);
  }

  // Only R/Y/B are applied. "NONE" is also what the server returns when it
  // has no record for this device, so it is not treated as "switch off".
  const char *phase = doc["phase"];
  if (phase && strlen(phase) == 1 &&
      (phase[0] == 'R' || phase[0] == 'Y' || phase[0] == 'B') &&
      phase[0] != activePhase)
  {
    Serial.printf("[CONFIG] Server phase is %s, switching\n", phase);
    executePhaseCommand(phase);
  }
}

// ==================== Commands ====================

void sendCommandResult(const String &commandId, bool ok, const String &result)
{
  if (!gsmReady || commandId.length() == 0) return;

  JsonDocument doc;
  doc["status"] = ok ? "executed" : "failed";
  doc["result"] = result;

  String payload;
  serializeJson(doc, payload);

  String path = String(API_COMMANDS_PATH) + "/" + commandId + "/result?api_key=" DEVICE_API_KEY;
  if (!httpPost(path, payload, nullptr).ok)
    Serial.println("[CMD] Could not report result for command " + commandId);
}

void rebootNow(const char *why)
{
  Serial.printf("[SYS] Rebooting: %s\n", why);
  delay(OTA_REBOOT_DELAY_MS);
  ESP.restart();
}

// Zeros the reported energy on the device and the server. Returns true if
// the server-side counter was reset too.
bool resetEnergyCounters()
{
  energyOffset = energy;
  saveEnergyOffset();

  // The server keeps its own energy total from power readings and ignores
  // the energy value the device sends, so it has to be reset as well.
  JsonDocument doc;
  doc["device_id"] = deviceID;
  String body;
  serializeJson(doc, body);

  return httpPost(API_RESET_ENERGY_PATH, body, nullptr).ok;
}

// Runs an OTA from a command or a telemetry reply. Refuses while a relay
// fault is active: reflashing the controller of a misbehaving contactor is
// the wrong moment. The relays keep their state during the download, then
// the board reboots, which drops the load until the phase is restored.
bool runOta(const String &url, const String &version, size_t size, const String &sha256, String &why)
{
  if (!safetyCheck() || faultActive())
  {
    why = "relay fault active: " + faultReason();
    reportFirmwareStatus("failed", why);
    return false;
  }

  Serial.printf("[OTA] v%s (%u bytes)\n", version.c_str(), (unsigned)size);
  if (performOTA(url, version, size, sha256)) return true;

  why = otaStatus.length() ? otaStatus : String("ota failed");
  return false;
}

void processCloudCommand(const String &commandId, const String &cmdType, JsonVariant params)
{
  if (cmdType == "swap_phase")
  {
    String phase = params["phase"] | "NONE";
    bool ok = executePhaseCommand(phase);
    String result = ok ? "Switched to " + phaseKey()
                       : (faultActive() ? "Switch failed: " + faultReason()
                                        : String("Switch failed: invalid phase ") + phase);
    sendCommandResult(commandId, ok, result);
    return;
  }

  if (cmdType == "set_switch_delay")
  {
    unsigned long d = params["delay_ms"] | 0UL;
    if (d < 500 || d > 30000)
    {
      sendCommandResult(commandId, false, "delay_ms must be 500..30000");
      return;
    }
    switchDelayMs = d;
    saveDelay();
    sendCommandResult(commandId, true, "Switch delay " + String(d) + " ms");
    return;
  }

  if (cmdType == "clear_fault")
  {
    if (!faultActive())
    {
      sendCommandResult(commandId, true, "No fault");
    }
    else
    {
      String reason = faultReason();
      bool ok = clearFault();
      sendCommandResult(commandId, ok, ok ? "Fault cleared (" + reason + ")"
                                          : "Fault remains: " + reason);
    }
    telemetryNow = true;
    return;
  }

  if (cmdType == "reset_energy")
  {
    bool serverReset = resetEnergyCounters();
    sendCommandResult(commandId, serverReset, serverReset ? "Energy reset (device + server)"
                                                          : "Device reset, server reset failed");
    return;
  }

  if (cmdType == "restart")
  {
    sendCommandResult(commandId, true, "Restarting");
    rebootNow("restart command");
    return;
  }

  if (cmdType == "ota")
  {
    String url     = params["firmware_url"] | "";
    String version = params["version"] | "";
    String sha256  = params["sha256"] | "";
    size_t size    = (size_t)(params["size"] | 0UL);

    if (url.length() == 0 || version.length() == 0 || size == 0)
    {
      sendCommandResult(commandId, false, "OTA params incomplete -- is that version uploaded?");
      return;
    }

    String why;
    if (runOta(url, version, size, sha256, why))
    {
      sendCommandResult(commandId, true, "Flashed v" + version);
      rebootNow("OTA complete");
    }
    else
    {
      sendCommandResult(commandId, false, why);
    }
    return;
  }

  // reset/sync commands meant for DTMS boards
  sendCommandResult(commandId, false, "Unsupported on swapper: " + cmdType);
}

// POST /api/data hands over any pending `ota` command in its reply, as a flat
// {firmware_url, version, size, sha256} object. Telemetry runs as often as
// the command poll, so OTA commands often arrive this way.
void handleTelemetryReply(const String &response)
{
  JsonDocument doc;
  if (deserializeJson(doc, response)) return;

  String url = doc["firmware_url"] | "";
  if (url.length() == 0) return;

  String version = doc["version"] | "";
  String sha256  = doc["sha256"] | "";
  size_t size    = (size_t)(doc["size"] | 0UL);
  if (version.length() == 0 || size == 0) return;

  Serial.println("[OTA] Update offered in telemetry reply: v" + version);
  String why;
  if (runOta(url, version, size, sha256, why))
    rebootNow("OTA complete");
  else
    Serial.println("[OTA] Not installed: " + why);
}

void pollCloudCommands()
{
  if (!gsmReady) return;

  String path = String(API_COMMANDS_PATH) + "/" + deviceID
              + "?device_id=" + deviceID + "&api_key=" DEVICE_API_KEY;

  String body;
  HttpResult res = httpGet(path, &body);
  if (!res.ok)
  {
    handleRequestFailure("Command poll", res);
    return;
  }
  lastRejectStatus = 0;

  if (!res.bodyRead)
  {
    // The server marks a command delivered before replying, so a lost
    // reply means a lost command.
    Serial.println("[CMD] Poll reply unreadable -- a queued command may have been lost");
    return;
  }

  JsonDocument doc;
  if (deserializeJson(doc, body))
  {
    printEscaped("[CMD] Unparseable poll reply:", body);
    return;
  }
  if (doc["command"].isNull()) return;

  String commandId   = doc["command"]["id"] | "";
  String commandType = doc["command"]["type"] | "";
  if (commandType.length() == 0) return;

  Serial.printf("[CMD] %s (%s)\n", commandType.c_str(), commandId.c_str());
  processCloudCommand(commandId, commandType, doc["command"]["params"]);
}

// ==================== Telemetry ====================

// The server uses "current_phase" (R/Y/B/NONE) to file the single-phase
// meter readings under the right phase and to update the swapper's state on
// the dashboard. "fault": true shows the swapper as faulted.
void sendTelemetry()
{
  if (!gsmReady) return;

  JsonDocument doc;
  doc["device_id"]     = deviceID;
  doc["fw_version"]    = FW_VERSION;
  doc["current_phase"] = phaseKey();
  doc["voltage"]       = voltage;
  doc["current"]       = current;
  doc["power"]         = power;
  doc["energy"]        = max(0.0f, energy - energyOffset);
  doc["frequency"]     = frequency;
  doc["pf"]            = pf;
  doc["meter_valid"]   = meterValid;
  doc["fault"]         = faultActive();
  if (faultActive()) doc["fault_reason"] = faultReason();
  doc["fb_r"]          = feedbackR_ON();
  doc["fb_y"]          = feedbackY_ON();
  doc["fb_b"]          = feedbackB_ON();

  String payload;
  serializeJson(doc, payload);

  String response;
  HttpResult res = httpPost(API_DATA_PATH, payload, &response);
  if (!res.ok)
  {
    handleRequestFailure("Telemetry", res);
    return;
  }
  lastRejectStatus = 0;
  Serial.printf("[DATA] Sent (phase %s%s)\n", phaseKey().c_str(), faultActive() ? ", FAULT" : "");

  if (res.bodyRead) handleTelemetryReply(response);
}

void sendHeartbeat()
{
  if (!gsmReady) return;

  JsonDocument doc;
  doc["device_id"]      = deviceID;
  doc["fw_version"]     = FW_VERSION;
  doc["phase"]          = phaseKey();
  doc["fault"]          = faultActive();
  doc["free_heap"]      = ESP.getFreeHeap();
  doc["uptime"]         = millis() / 1000;
  doc["rssi"]           = gsmSignalDbm();
  doc["restart_reason"] = resetReasonName();
  doc["boot_count"]     = bootCount;

  String payload;
  serializeJson(doc, payload);

  HttpResult res = httpPost(API_HEARTBEAT_PATH, payload, nullptr);
  if (!res.ok) handleRequestFailure("Heartbeat", res);
}

// ==================== Serial console ====================

void printHelp()
{
  Serial.println();
  Serial.println("========== SWAPPER SERIAL COMMANDS ==========");
  Serial.println("R / Y / B       -> Switch to that phase");
  Serial.println("OFF             -> Turn all phases OFF");
  Serial.println("SWAP <R|Y|B>    -> Same as R / Y / B");
  Serial.println("STATUS          -> Relays, feedback, fault, network, meter");
  Serial.println("CLEAR           -> Clear a fault (if feedback now matches)");
  Serial.println("DATA            -> Meter readings");
  Serial.println("GSM             -> Show GSM status, restart modem if offline");
  Serial.println("APN <apn>       -> Change SIM APN");
  Serial.println("DELAY <ms>      -> Change switching delay (500-30000)");
  Serial.println("RESTART         -> Restart ESP32");
  Serial.println("=============================================");
}

void printStatus()
{
  printRelayStatus();

  Serial.println();
  Serial.println("===== DEVICE STATUS =====");
  Serial.println("Device ID    : " + deviceID);
  Serial.println("Firmware     : " FW_VERSION " (" FW_DEVICE_TYPE ")");
  Serial.printf("GSM          : %s", gsmReady ? "READY" : "OFFLINE");
  if (gsmReady) Serial.printf(" (%d dBm)", gsmSignalDbm());
  Serial.println();
  Serial.printf("APN          : %s\n", gsmAPN.c_str());
  if (lastRejectStatus)
    Serial.printf("API error    : last request rejected with HTTP %d\n", lastRejectStatus);
  Serial.printf("Switch delay : %lu ms\n", switchDelayMs);
  Serial.printf("Boot         : #%lu (%s)\n", (unsigned long)bootCount, resetReasonName());
  Serial.printf("Meter        : %s, %.1f V, %.3f A, %.1f W, %.3f kWh\n",
                meterValid ? "OK" : "NO RESPONSE", voltage, current, power,
                max(0.0f, energy - energyOffset));
  Serial.println("=========================");
}

void executeLocalCommand(const String &command)
{
  String cmd = command;
  cmd.trim();
  if (cmd.length() == 0) return;

  String upper = cmd;
  upper.toUpperCase();

  if (upper == "HELP")   { printHelp(); return; }
  if (upper == "STATUS") { printStatus(); return; }

  if (upper == "DATA")
  {
    Serial.printf("V=%.2f V, I=%.3f A, P=%.2f W, E=%.3f kWh, F=%.2f Hz, PF=%.3f (%s)\n",
                  voltage, current, power, max(0.0f, energy - energyOffset), frequency, pf,
                  meterValid ? "valid" : "meter not answering");
    return;
  }

  if (upper == "GSM")
  {
    Serial.printf("[GSM] %s, APN %s\n", gsmReady ? "READY" : "OFFLINE", gsmAPN.c_str());
    if (!gsmReady) startSIM();
    return;
  }

  if (upper == "CLEAR")
  {
    if (!faultActive()) Serial.println("[FAULT] No fault");
    else if (clearFault()) Serial.println("[FAULT] Cleared");
    else Serial.println("[FAULT] Still present: " + faultReason());
    return;
  }

  if (upper == "R" || upper == "Y" || upper == "B" || upper == "OFF" || upper == "NONE")
  {
    Serial.println(executePhaseCommand(upper) ? "[SERIAL] PHASE COMMAND OK" : "[SERIAL] PHASE COMMAND FAILED");
    return;
  }

  if (upper.startsWith("SWAP "))
  {
    Serial.println(executePhaseCommand(cmd.substring(5)) ? "[SERIAL] SWAP OK" : "[SERIAL] SWAP FAILED");
    return;
  }

  if (upper.startsWith("APN "))
  {
    String apn = cmd.substring(4);
    apn.trim();
    if (apn.length() == 0)
    {
      Serial.println("[SIM] APN cannot be empty");
      return;
    }
    // The APN goes inside a quoted AT command; refuse anything that could
    // break out of the quotes.
    for (size_t i = 0; i < apn.length(); i++)
    {
      char c = apn.charAt(i);
      if (c == '"' || c == '\\' || (unsigned char)c < 0x20)
      {
        Serial.println("[SIM] APN contains an invalid character");
        return;
      }
    }
    gsmAPN = apn;
    saveAPN();
    Serial.printf("[SIM] APN saved: %s\n", gsmAPN.c_str());
    gsmReady = false;
    startSIM();
    return;
  }

  if (upper.startsWith("DELAY "))
  {
    unsigned long d = strtoul(cmd.substring(6).c_str(), nullptr, 10);
    if (d < 500 || d > 30000)
    {
      Serial.println("[DELAY] Valid range: 500 - 30000 ms");
      return;
    }
    switchDelayMs = d;
    saveDelay();
    Serial.printf("[DELAY] Set to %lu ms\n", switchDelayMs);
    return;
  }

  if (upper == "RESTART")
  {
    Serial.println("[SERIAL] Restarting...");
    delay(300);
    ESP.restart();
    return;
  }

  Serial.println("[SERIAL] Unknown command. Type HELP.");
}

void handleSerial()
{
  while (Serial.available())
  {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n')
    {
      executeLocalCommand(serialLine);
      serialLine = "";
    }
    else if (serialLine.length() < 160)
    {
      serialLine += c;
    }
  }
}

// ==================== Setup ====================

void setup()
{
  // Relays off before anything else.
  initRelays();

  Serial.begin(SERIAL_BAUD);
  watchdogBegin();

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  loadSettings();
  deviceID = getDeviceID();
  setupOTA();

  Serial.println();
  Serial.println("==============================================");
  Serial.println("        CHETRIKA RAYZ - PHASE SWAPPER");
  Serial.println("==============================================");
  Serial.printf("Device ID : %s\n", deviceID.c_str());
  Serial.printf("Firmware  : %s\n", FW_VERSION);
  Serial.printf("Boot      : #%lu (%s)\n", (unsigned long)bootCount, resetReasonName());
  Serial.printf("Relays    : R %d, Y %d, B %d\n", RELAY_R_PIN, RELAY_Y_PIN, RELAY_B_PIN);
  Serial.printf("Feedback  : R %d, Y %d, B %d (LOW = closed)\n", FB_R, FB_Y, FB_B);
  Serial.printf("PZEM      : RX %d, TX %d\n", PZEM_RX_PIN, PZEM_TX_PIN);
  Serial.printf("Modem     : RX %d, TX %d\n", GSM_RX, GSM_TX);
  Serial.printf("Delay     : %lu ms\n", switchDelayMs);
  Serial.println("==============================================");

  if (String(DEVICE_API_KEY) == "cms-device-key-default")
    Serial.println("[WARN] DEVICE_API_KEY is the shared default key. Set a real one before field use.");

  initLocalPZEM();

  // Restore the phase from before the reboot, before the modem starts (which
  // can take a minute), so the load is back as soon as possible.
  char restoredPhase = loadPhase();
  if (restoredPhase != 'N')
  {
    Serial.printf("[NVS] Restoring last phase %c\n", restoredPhase);
    switchToPhase(restoredPhase);
  }

  readMeter(pzemN, voltage, current, power, energy, frequency, pf);
  lastPZEMRead = millis();

  if (startSIM())
    fetchDeviceConfig();

  unsigned long now = millis();
  lastGSMRetry = now;
  lastCommandPoll = now;
  lastHeartbeat = now;
  telemetryNow = true;

  Serial.println("Ready. Type HELP for serial commands.");
}

// ==================== Loop ====================

void loop()
{
  watchdogFeed();

  unsigned long now = millis();

  handleSerial();

  if (now - lastPZEMRead >= PZEM_READ_INTERVAL_MS)
  {
    lastPZEMRead = now;
    readMeter(pzemN, voltage, current, power, energy, frequency, pf);
  }

  safetyCheck();
  monitorFeedback();

  digitalWrite(LED_PIN, gsmReady ? HIGH : ((now / 500) % 2));

  if (!gsmReady)
  {
    maintainSIM(now);
    return;
  }

  // One network request per pass. Telemetry runs on a fixed 10 s grid
  // (measured from the start of each send), plus immediately after a phase
  // change. A command poll or heartbeat overdue by a full extra interval
  // goes first, so slow requests cannot starve them.
  const bool pollStarved      = now - lastCommandPoll >= 2 * COMMAND_INTERVAL_MS;
  const bool heartbeatStarved = now - lastHeartbeat   >= 2 * HEARTBEAT_INTERVAL_MS;

  if (pollStarved)
  {
    pollCloudCommands();
    lastCommandPoll = millis();
  }
  else if (heartbeatStarved)
  {
    sendHeartbeat();
    lastHeartbeat = millis();
  }
  else if (telemetryNow || now - lastSendAttempt >= TELEMETRY_INTERVAL_MS)
  {
    if (telemetryNow)
    {
      telemetryNow = false;
      lastSendAttempt = now;
    }
    else
    {
      lastSendAttempt += TELEMETRY_INTERVAL_MS;
      if (now - lastSendAttempt >= TELEMETRY_INTERVAL_MS)
        lastSendAttempt = now;
    }
    sendTelemetry();
  }
  else if (now - lastCommandPoll >= COMMAND_INTERVAL_MS)
  {
    pollCloudCommands();
    lastCommandPoll = millis();
  }
  else if (now - lastHeartbeat >= HEARTBEAT_INTERVAL_MS)
  {
    sendHeartbeat();
    lastHeartbeat = millis();
  }

  // No automatic update check on the swapper: it is only updated by an `ota`
  // command from the website (see FW_CHANNEL in firmware.h).
}
