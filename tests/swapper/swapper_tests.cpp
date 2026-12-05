// Phase swapper firmware tests.
//
// Builds the real swapper.ino against host stubs, simulated contactors and a
// fake SIMCom A7677S, then runs one named scenario per process (fresh boot,
// empty NVS). Time is virtual, so long scenarios run in seconds.
//
// Run all tests with tests/run.sh swapper. Run one with:
//   tests/build/swapper_tests <test-name>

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

#include "swapper.ino"
#include "test_support.h"

// ============================================================================
// Simulated contactors
// ============================================================================
// Each relay drives a contactor that closes or opens CONTACT_MS after its
// relay changes, and reports its state on a feedback input (LOW = closed).
// Faults can be injected per contactor.

static const uint64_t CONTACT_US = 40000;   // 40 ms mechanical delay

struct Contactor
{
  char name;
  int relayPin, fbPin;
  bool closedBefore = false;   // state before the last relay change
  bool target = false;         // state the relay is driving towards
  uint64_t changeAt = 0;
  bool everClosed = false;

  // Fault injection
  bool welded = false;         // once closed, never opens
  bool deadCoil = false;       // never closes
  uint64_t dropFrom = 0, dropTo = 0;   // reads open in [dropFrom, dropTo)

  bool closed() const
  {
    const uint64_t now = g_vt_us;
    if (deadCoil) return false;
    if (dropFrom && now >= dropFrom && (dropTo == 0 || now < dropTo)) return false;
    bool c = (now >= changeAt) ? target : closedBefore;
    if (welded && everClosed) return true;
    return c;
  }
};

static Contactor contactors[3] = {
  { 'R', RELAY_R_PIN, FB_R },
  { 'Y', RELAY_Y_PIN, FB_Y },
  { 'B', RELAY_B_PIN, FB_B },
};

static Contactor &contactor(char n)
{
  for (auto &c : contactors) if (c.name == n) return c;
  return contactors[0];
}

// Observations across the whole run
static int maxRelaysOn = 0;          // relay outputs on at the same time
static int maxContactorsClosed = 0;  // contactors closed at the same time
static std::map<int, bool> everDrivenOn;   // relay pin -> ever set LOW

static int countClosed()
{
  int n = 0;
  for (auto &c : contactors) if (c.closed()) n++;
  return n;
}

static void installHardware()
{
  gpio().writeHook = [](int pin, int v) {
    for (auto &c : contactors)
      if (c.relayPin == pin)
      {
        bool want = (v == LOW);
        if (want == c.target) break;
        c.closedBefore = c.closed();
        c.target = want;
        c.changeAt = g_vt_us + CONTACT_US;
        if (want && !c.deadCoil) c.everClosed = true;
        if (want) everDrivenOn[pin] = true;
      }
    int on = 0;
    for (auto &c : contactors) if (gpio().level[c.relayPin] == LOW && gpio().mode[c.relayPin] == OUTPUT) on++;
    if (on > maxRelaysOn) maxRelaysOn = on;
  };

  gpio().readHook = [](int pin) -> int {
    int closedNow = countClosed();
    if (closedNow > maxContactorsClosed) maxContactorsClosed = closedNow;
    for (auto &c : contactors)
      if (c.fbPin == pin) return c.closed() ? LOW : HIGH;
    return -1;
  };
}

// ============================================================================
// Helpers
// ============================================================================

static int g_cmdSeq = 0;

static std::string queueCommand(const std::string &type, const std::string &params = "{}")
{
  std::string id = "c" + std::to_string(++g_cmdSeq);
  modem.commands.push_back("{\"command\":{\"id\":\"" + id + "\",\"type\":\"" + type
                           + "\",\"params\":" + params + "}}");
  return id;
}

// The result body POSTed for command `id`, or "" if none yet.
static std::string resultFor(const std::string &id)
{
  for (size_t i = 0; i < modem.commandResultUrls.size(); i++)
    if (modem.commandResultUrls[i].find("/api/commands/" + id + "/result") != std::string::npos)
      return modem.commandResults[i];
  return "";
}

static bool has(const std::string &s, const std::string &part) { return s.find(part) != std::string::npos; }

static std::string lastTelemetry()
{
  return modem.dataBodies.empty() ? "" : modem.dataBodies.back();
}

// Boots with simulated hardware. `nvsPhase` is the phase saved before the
// "reboot" ('N' = none).
static void bootSwapper(char nvsPhase = 'N')
{
  installHardware();
  if (nvsPhase != 'N') nvsStore()["swapper/lastPhase"] = std::string(1, nvsPhase);
  boot();
}

static void checkNeverTwoOn()
{
  check(maxRelaysOn <= 1, "never more than one relay output on (max " + std::to_string(maxRelaysOn) + ")");
  check(maxContactorsClosed <= 1 || contactor('R').welded || contactor('Y').welded || contactor('B').welded,
        "never more than one contactor closed (max " + std::to_string(maxContactorsClosed) + ")");
}

// Runs until `cond` is true or `maxS` simulated seconds pass. Returns the
// time it took, or -1.
static double runUntil(std::function<bool()> cond, double maxS)
{
  const uint64_t start = g_vt_us, end = g_vt_us + (uint64_t)(maxS * 1e6);
  while (g_vt_us < end)
  {
    loop();
    if (cond()) return (g_vt_us - start) / 1e6;
  }
  return -1;
}

static const size_t IMAGE_SIZE = 431293;

// ============================================================================
// Tests: switching
// ============================================================================

static void test_swap_basic()
{
  bootSwapper();
  check(activePhase == 'N', "boots with all phases off");

  std::string id = queueCommand("swap_phase", "{\"phase\":\"R\"}");
  double t = runUntil([&] { return !resultFor(id).empty(); }, 60);
  printf("    swap command to verified R: %.1f s\n", t);
  check(activePhase == 'R' && contactor('R').closed(), "switched to R and feedback verified");
  check(has(resultFor(id), "\"executed\"") && has(resultFor(id), "Switched to R"), "command acknowledged as executed");
  check(t > 0 && t < 25, "applied within 25 s of being queued (poll + request + 3 s delay)");
  check(nvsStore()["swapper/lastPhase"] == "R", "phase saved for the next boot");

  size_t sends = modem.dataBodies.size();
  runUntil([&] { return modem.dataBodies.size() > sends; }, 15);
  check(has(lastTelemetry(), "\"current_phase\":\"R\"") && has(lastTelemetry(), "\"fault\":false"),
        "telemetry reports phase R, no fault");

  id = queueCommand("swap_phase", "{\"phase\":\"Y\"}");
  runUntil([&] { return !resultFor(id).empty(); }, 60);
  check(activePhase == 'Y' && contactor('Y').closed() && !contactor('R').closed(), "swapped R -> Y");

  id = queueCommand("swap_phase", "{\"phase\":\"NONE\"}");
  runUntil([&] { return !resultFor(id).empty(); }, 60);
  check(activePhase == 'N' && countClosed() == 0, "NONE switches everything off");
  checkNeverTwoOn();
}

static void test_swap_close_fails()
{
  bootSwapper();
  contactor('Y').deadCoil = true;

  std::string id = queueCommand("swap_phase", "{\"phase\":\"Y\"}");
  runUntil([&] { return !resultFor(id).empty(); }, 60);
  check(has(resultFor(id), "\"failed\"") && has(resultFor(id), "Y contactor did not close"),
        "result: failed, Y contactor did not close");
  check(activePhase == 'N' && countRelaysOn() == 0, "all relays left off");

  size_t sends = modem.dataBodies.size();
  runUntil([&] { return modem.dataBodies.size() > sends; }, 15);
  check(has(lastTelemetry(), "\"fault\":true") && has(lastTelemetry(), "Y contactor did not close"),
        "telemetry reports the fault and its reason");

  std::string clr = queueCommand("clear_fault");
  runUntil([&] { return !resultFor(clr).empty(); }, 30);
  check(has(resultFor(clr), "\"executed\"") && !faultActive(), "clear_fault clears it (all contactors open)");
  checkNeverTwoOn();
}

// R is welded closed: swapping to Y must not close Y.
static void test_swap_release_fails()
{
  bootSwapper('R');
  check(activePhase == 'R', "boot restores R from NVS");
  contactor('R').welded = true;

  std::string id = queueCommand("swap_phase", "{\"phase\":\"Y\"}");
  runUntil([&] { return !resultFor(id).empty(); }, 60);
  check(has(resultFor(id), "R contactor did not release"), "result: R contactor did not release");
  check(!everDrivenOn[RELAY_Y_PIN], "Y relay was never energised (no phase-to-phase short)");
  check(faultActive(), "fault latched");
  runFor(5);
  check(faultReason() == "R contactor did not release", "the original fault is kept (not overwritten by the monitor)");

  // Welded R stays closed while R is no longer commanded: clearing must fail.
  std::string clr = queueCommand("clear_fault");
  runUntil([&] { return !resultFor(clr).empty(); }, 30);
  check(has(resultFor(clr), "\"failed\"") && faultActive(), "clear_fault refused while R still reads closed");
}

static void test_dropout_reported()
{
  bootSwapper('R');
  runFor(20);
  check(!faultActive(), "no fault while R is healthy");

  contactor('R').dropFrom = g_vt_us;   // drops out, stays out
  runFor(3);
  check(faultActive() && faultReason() == "R contactor dropped out", "dropout reported after the debounce");
  check(gpio().level[RELAY_R_PIN] == LOW && activePhase == 'R', "report only: R relay left as commanded");

  size_t sends = modem.dataBodies.size();
  runUntil([&] { return modem.dataBodies.size() > sends; }, 15);
  check(has(lastTelemetry(), "\"fault\":true") && has(lastTelemetry(), "dropped out"), "telemetry reports it");

  std::string clr = queueCommand("clear_fault");
  runUntil([&] { return !resultFor(clr).empty(); }, 30);
  check(has(resultFor(clr), "\"failed\""), "clear_fault refused while R is still out");

  contactor('R').dropTo = g_vt_us;     // contactor recovers
  clr = queueCommand("clear_fault");
  runUntil([&] { return !resultFor(clr).empty(); }, 30);
  check(has(resultFor(clr), "\"executed\"") && !faultActive(), "cleared once R reads closed again");
}

static void test_feedback_glitch_ignored()
{
  bootSwapper('R');
  runFor(5);
  contactor('R').dropFrom = g_vt_us;
  contactor('R').dropTo = g_vt_us + 300000;   // 300 ms bounce
  runFor(10);
  check(!faultActive(), "a 300 ms feedback glitch is not reported");
}

static void test_boot_restore_and_server_phase()
{
  modem.devicePhaseReply = "{\"phase\":\"B\",\"switch_delay\":2000}";
  bootSwapper('Y');
  check(activePhase == 'B', "server phase B applied after the NVS phase Y");
  check(switchDelayMs == 2000, "server switch delay applied");
  check(everDrivenOn[RELAY_Y_PIN], "Y was restored first (load back before the modem is up)");
  checkNeverTwoOn();
}

// Server's "NONE" also means "no record"; it must not switch the load off.
static void test_server_none_keeps_phase()
{
  modem.devicePhaseReply = "{\"phase\":\"NONE\",\"switch_delay\":3000}";
  bootSwapper('R');
  check(activePhase == 'R', "R kept when the server reports NONE");
}

static void test_set_switch_delay()
{
  bootSwapper();
  std::string bad = queueCommand("set_switch_delay", "{\"delay_ms\":100}");
  std::string good = queueCommand("set_switch_delay", "{\"delay_ms\":5000}");
  runUntil([&] { return !resultFor(good).empty(); }, 60);
  check(has(resultFor(bad), "\"failed\""), "100 ms refused");
  check(has(resultFor(good), "\"executed\"") && switchDelayMs == 5000, "5000 ms applied");
  check(nvsStore()["swapper/delay"] == "5000", "and saved");
}

// ============================================================================
// Tests: meter
// ============================================================================

static void test_meter_off_reports_zero()
{
  bootSwapper('R');
  runFor(5);
  check(meterValid && voltage > 200, "meter reads 230 V on R");

  // One failed read keeps the last values.
  pzemSim().voltage = NAN;
  readMeter(pzemN, voltage, current, power, energy, frequency, pf);
  check(voltage > 200 && meterValid, "one failed read keeps the last reading");

  // Output switched off: the PZEM loses power and stops answering.
  std::string id = queueCommand("swap_phase", "{\"phase\":\"NONE\"}");
  runUntil([&] { return !resultFor(id).empty(); }, 60);
  size_t sends = modem.dataBodies.size();
  runUntil([&] { return modem.dataBodies.size() > sends + 1; }, 30);
  check(voltage == 0 && power == 0 && !meterValid, "after repeated failed reads, readings are 0");
  check(has(lastTelemetry(), "\"voltage\":0") && has(lastTelemetry(), "\"meter_valid\":false"),
        "telemetry shows 0 V instead of the old 230 V");
}

// ============================================================================
// Tests: OTA
// ============================================================================

static void test_ota_wrong_device_refused()
{
  bootSwapper('R');
  modem.image = makeImage(IMAGE_SIZE, 30, "CRZ-FW-DEVICE:DTMS;");
  std::string id = queueCommand("ota", "{\"firmware_url\":\"https://srv/api/iot/firmware/download/2.2.2?token=t\","
                                       "\"version\":\"2.2.2\",\"size\":" + std::to_string(modem.image.size())
                                       + ",\"sha256\":\"" + FakeModem::sha256Hex(modem.image) + "\"}");
  runUntil([&] { return !resultFor(id).empty(); }, 600);
  check(has(resultFor(id), "\"failed\"") && has(resultFor(id), "not a SWAPPER"), "DTMS image refused");
  check(!Update.committed && ESP.restarts == 0, "nothing installed, no reboot");
  check(activePhase == 'R' && gpio().level[RELAY_R_PIN] == LOW, "load stayed on R throughout");
}

static void test_ota_command_ok()
{
  bootSwapper('R');
  modem.image = makeImage(IMAGE_SIZE, 31);
  std::string id = queueCommand("ota", "{\"firmware_url\":\"https://srv/api/iot/firmware/download/1.3.1?token=t\","
                                       "\"version\":\"1.3.1\",\"size\":" + std::to_string(modem.image.size())
                                       + ",\"sha256\":\"" + FakeModem::sha256Hex(modem.image) + "\"}");
  runUntil([&] { return !resultFor(id).empty(); }, 600);
  check(Update.committed && Update.image == modem.image, "swapper image installed byte-for-byte");
  check(has(resultFor(id), "\"executed\"") && has(resultFor(id), "Flashed v1.3.1"),
        "acknowledged as executed only after flashing");
  check(ESP.restarts == 1, "rebooted into the new image");
}

// The server usually hands OTA commands to the telemetry POST.
static void test_ota_via_telemetry_reply()
{
  bootSwapper();
  modem.image = makeImage(IMAGE_SIZE, 32);
  modem.imageVersion = "1.3.1";
  modem.inlineOtaOffer = true;
  runUntil([&] { return ESP.restarts > 0; }, 600);
  check(Update.committed && Update.image == modem.image, "OTA offered in a telemetry reply is installed");
}

static void test_ota_refused_during_fault()
{
  bootSwapper();
  contactor('Y').deadCoil = true;
  std::string sw = queueCommand("swap_phase", "{\"phase\":\"Y\"}");
  runUntil([&] { return !resultFor(sw).empty(); }, 60);

  modem.image = makeImage(IMAGE_SIZE, 33);
  std::string id = queueCommand("ota", "{\"firmware_url\":\"https://srv/x?token=t\",\"version\":\"1.3.1\",\"size\":"
                                       + std::to_string(modem.image.size()) + ",\"sha256\":\""
                                       + FakeModem::sha256Hex(modem.image) + "\"}");
  runUntil([&] { return !resultFor(id).empty(); }, 60);
  check(has(resultFor(id), "relay fault active"), "OTA refused while a relay fault is latched");
  check(Update.begins == 0, "flash never touched");
}

static void test_no_automatic_update()
{
  modem.offerUpdate = true;
  modem.image = makeImage(IMAGE_SIZE, 34);
  bootSwapper();
  runFor(2 * 3600);
  check(modem.fwChecks == 0 && Update.begins == 0, "no firmware check in 2 hours (updates only by command)");
}

// ============================================================================
// Tests: network and timing
// ============================================================================

static void test_telemetry_cadence()
{
  bootSwapper('R');
  runFor(10 * 60);
  GapStats t = gaps(modem.dataStarts, 30), p = gaps(modem.pollStarts, 30);
  printf("    telemetry gap avg %.1f s (%zu), poll gap avg %.1f s (%zu)\n", t.avg, t.count, p.avg, p.count);
  check(t.avg > 9.5 && t.avg < 10.5, "telemetry averages 10 s (was continuous)");
  check(p.avg > 9.5 && p.avg < 16, "command polls every 10-16 s (was every second)");
  check(gaps(modem.heartbeatStarts, 30).avg < 75, "heartbeats about every 60 s");
}

static void test_modem_slow_boot()
{
  modem.readyAtS = 18;
  bootSwapper('R');
  check(gsmReady, "modem found although it took 18 s to boot");
  check(activePhase == 'R', "phase restored before the modem was ready");
  runFor(60);
  check(modem.dataStarts.size() >= 4, "telemetry flowing within a minute");
}

static void test_unsupported_command()
{
  bootSwapper();
  std::string id = queueCommand("sync_time");
  runUntil([&] { return !resultFor(id).empty(); }, 60);
  check(has(resultFor(id), "\"failed\"") && has(resultFor(id), "Unsupported"), "DTMS-only command acknowledged as failed");
}

static void test_watchdog()
{
  modem.latencyMs = 12000;
  bootSwapper('R');
  check(wdtStats().subscribed, "watchdog armed");

  std::string d = queueCommand("set_switch_delay", "{\"delay_ms\":30000}");
  std::string s = queueCommand("swap_phase", "{\"phase\":\"B\"}");
  runUntil([&] { return !resultFor(s).empty(); }, 300);
  check(activePhase == 'B', "swap with the longest (30 s) delay completes");
  runFor(5 * 60);

  double maxGap = wdtStats().maxGapUs / 1e6;
  printf("    longest gap between watchdog feeds: %.1f s\n", maxGap);
  check(maxGap < WATCHDOG_TIMEOUT_S / 2.0, "every feed gap is under half the timeout");
  (void)d;
}

// ============================================================================

struct Test { const char *name; void (*fn)(); };

static const Test TESTS[] = {
  { "swap_basic",                  test_swap_basic },
  { "swap_close_fails",            test_swap_close_fails },
  { "swap_release_fails",          test_swap_release_fails },
  { "dropout_reported",            test_dropout_reported },
  { "feedback_glitch_ignored",     test_feedback_glitch_ignored },
  { "boot_restore_and_server_phase", test_boot_restore_and_server_phase },
  { "server_none_keeps_phase",     test_server_none_keeps_phase },
  { "set_switch_delay",            test_set_switch_delay },
  { "meter_off_reports_zero",      test_meter_off_reports_zero },
  { "ota_wrong_device_refused",    test_ota_wrong_device_refused },
  { "ota_command_ok",              test_ota_command_ok },
  { "ota_via_telemetry_reply",     test_ota_via_telemetry_reply },
  { "ota_refused_during_fault",    test_ota_refused_during_fault },
  { "no_automatic_update",         test_no_automatic_update },
  { "telemetry_cadence",           test_telemetry_cadence },
  { "modem_slow_boot",             test_modem_slow_boot },
  { "unsupported_command",         test_unsupported_command },
  { "watchdog",                    test_watchdog },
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
