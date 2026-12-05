#pragma once

#include <Arduino.h>
#include "firmware.h"

// ============================================================
// SWAPPER RELAY + FEEDBACK CONTROL
// All pins/timing come from firmware.h.
//
// Switching (switchToPhase) is break-before-make: all relays off, wait the
// switch delay, confirm every contactor has released, then close the new
// one and confirm its feedback. It refuses to close a contactor while any
// other one still reads closed, so a stuck contactor cannot cause a
// phase-to-phase short during a swap.
//
// Between swaps, monitorFeedback() compares the feedback inputs with the
// commanded phase and records a fault when they disagree for longer than
// FEEDBACK_MISMATCH_DEBOUNCE_MS. Faults are reported (telemetry `fault`
// and `fault_reason`, the serial STATUS command) and stay latched until
// cleared. Monitoring does not switch relays on its own.
// ============================================================

extern unsigned long switchDelayMs;
extern char activePhase;

enum class RelayFault
{
  None,
  ReleaseFailed,   // during a swap, a contactor stayed closed after its relay was released
  CloseFailed,     // during a swap, the new contactor's feedback never appeared
  DroppedOut,      // between swaps, the commanded contactor's feedback went off
  UnexpectedOn,    // between swaps, a contactor that should be open reads closed
  OutputConflict   // more than one relay output was on (all relays were switched off)
};

struct RelayFaultState
{
  RelayFault kind = RelayFault::None;
  char phase = 'N';          // the contactor the fault is about
  unsigned long atMs = 0;
};

inline RelayFaultState &relayFault()
{
  static RelayFaultState f;
  return f;
}

inline bool faultActive() { return relayFault().kind != RelayFault::None; }

inline void latchFault(RelayFault kind, char phase)
{
  RelayFaultState &f = relayFault();
  if (f.kind == kind && f.phase == phase) return;
  f.kind = kind;
  f.phase = phase;
  f.atMs = millis();
}

// Human-readable fault description, used in telemetry and command results.
inline String faultReason()
{
  const RelayFaultState &f = relayFault();
  String p = String(f.phase);
  switch (f.kind)
  {
    case RelayFault::None:           return "";
    case RelayFault::ReleaseFailed:  return p + " contactor did not release";
    case RelayFault::CloseFailed:    return p + " contactor did not close";
    case RelayFault::DroppedOut:     return p + " contactor dropped out";
    case RelayFault::UnexpectedOn:   return p + " contactor closed but not commanded";
    case RelayFault::OutputConflict: return "more than one relay output on";
  }
  return "unknown fault";
}

inline void initRelays()
{
    // Latch the OFF level into the output register BEFORE switching the
    // pin to OUTPUT mode, so the relay inputs never see an undefined level.
    digitalWrite(RELAY_R_PIN, HIGH);
    digitalWrite(RELAY_Y_PIN, HIGH);
    digitalWrite(RELAY_B_PIN, HIGH);

    pinMode(RELAY_R_PIN, OUTPUT);
    pinMode(RELAY_Y_PIN, OUTPUT);
    pinMode(RELAY_B_PIN, OUTPUT);

    // External pull-ups on the board; these pins have no internal ones.
    pinMode(FB_R, INPUT);
    pinMode(FB_Y, INPUT);
    pinMode(FB_B, INPUT);

    // Re-assert, since pinMode() on some cores can reset output state.
    digitalWrite(RELAY_R_PIN, HIGH);
    digitalWrite(RELAY_Y_PIN, HIGH);
    digitalWrite(RELAY_B_PIN, HIGH);

    activePhase = 'N';
}

inline void allRelaysOff()
{
    digitalWrite(RELAY_R_PIN, HIGH);
    digitalWrite(RELAY_Y_PIN, HIGH);
    digitalWrite(RELAY_B_PIN, HIGH);
    activePhase = 'N';
}

inline bool feedbackR_ON() { return digitalRead(FB_R) == FEEDBACK_ON; }
inline bool feedbackY_ON() { return digitalRead(FB_Y) == FEEDBACK_ON; }
inline bool feedbackB_ON() { return digitalRead(FB_B) == FEEDBACK_ON; }

inline bool verifyAllFeedbackOff()
{
    return digitalRead(FB_R) == FEEDBACK_OFF &&
           digitalRead(FB_Y) == FEEDBACK_OFF &&
           digitalRead(FB_B) == FEEDBACK_OFF;
}

inline bool verifyPhaseFeedback(char phase)
{
    bool r = feedbackR_ON();
    bool y = feedbackY_ON();
    bool b = feedbackB_ON();

    if (phase == 'R') return r && !y && !b;
    if (phase == 'Y') return !r && y && !b;
    if (phase == 'B') return !r && !y && b;
    if (phase == 'N') return !r && !y && !b;

    return false;
}

// The first contactor that reads closed, other than `except`, or 'N'.
inline char firstClosedExcept(char except)
{
    if (except != 'R' && feedbackR_ON()) return 'R';
    if (except != 'Y' && feedbackY_ON()) return 'Y';
    if (except != 'B' && feedbackB_ON()) return 'B';
    return 'N';
}

inline int countRelaysOn()
{
    int count = 0;
    if (digitalRead(RELAY_R_PIN) == LOW) count++;
    if (digitalRead(RELAY_Y_PIN) == LOW) count++;
    if (digitalRead(RELAY_B_PIN) == LOW) count++;
    return count;
}

// Last line of defence: more than one relay output on is never allowed.
inline bool safetyCheck()
{
    if (countRelaysOn() > 1)
    {
        Serial.println("[FAULT] Multiple relay outputs ON -- all relays OFF");
        allRelaysOff();
        latchFault(RelayFault::OutputConflict, 'N');
        return false;
    }

    return true;
}

inline bool switchToPhase(char phase)
{
    phase = toupper(phase);

    if (phase != 'R' && phase != 'Y' && phase != 'B' && phase != 'N')
    {
        Serial.println("[FAULT] Invalid phase");
        return false;
    }

    if (phase == activePhase)
        return verifyPhaseFeedback(phase);

    Serial.print("[SWAPPER] Switching to ");
    Serial.println(phase);

    // Break-before-make.
    allRelaysOff();
    delay(switchDelayMs);

    if (!verifyAllFeedbackOff())
    {
        char stuck = firstClosedExcept('N');
        Serial.printf("[FAULT] %c contactor did not release -- not closing another phase\n", stuck);
        allRelaysOff();
        latchFault(RelayFault::ReleaseFailed, stuck);
        return false;
    }

    if (phase == 'N')
    {
        Serial.println("[SWAPPER] All phases OFF");
        relayFault() = RelayFaultState();   // verified all open: state is consistent
        return true;
    }

    if (phase == 'R') digitalWrite(RELAY_R_PIN, LOW);
    if (phase == 'Y') digitalWrite(RELAY_Y_PIN, LOW);
    if (phase == 'B') digitalWrite(RELAY_B_PIN, LOW);

    delay(FEEDBACK_SETTLE_MS);

    if (countRelaysOn() != 1)
    {
        Serial.println("[FAULT] Relay interlock violation");
        allRelaysOff();
        latchFault(RelayFault::OutputConflict, 'N');
        return false;
    }

    unsigned long start = millis();
    while (millis() - start < FEEDBACK_TIMEOUT_MS)
    {
        if (verifyPhaseFeedback(phase))
        {
            activePhase = phase;
            relayFault() = RelayFaultState();   // verified: state is consistent
            Serial.print("[SWAPPER] Phase verified: ");
            Serial.println(activePhase);
            return true;
        }
        delay(20);
    }

    Serial.printf("[FAULT] %c contactor did not close -- all relays OFF\n", phase);
    allRelaysOff();
    latchFault(RelayFault::CloseFailed, phase);
    return false;
}

// Call every loop pass. Records a fault when the feedback has disagreed with
// the commanded phase for FEEDBACK_MISMATCH_DEBOUNCE_MS. Report-only: it
// does not switch any relay.
inline void monitorFeedback()
{
    static unsigned long mismatchSince = 0;
    static bool mismatching = false;

    if (verifyPhaseFeedback(activePhase))
    {
        mismatching = false;
        return;
    }

    unsigned long now = millis();
    if (!mismatching)
    {
        mismatching = true;
        mismatchSince = now;
        return;
    }
    if (now - mismatchSince < FEEDBACK_MISMATCH_DEBOUNCE_MS) return;

    // Keep the first fault until it is cleared: a failed swap followed by the
    // mismatch it leaves behind is one problem, and the first record (for
    // example "did not release") says more about its cause.
    if (faultActive()) return;

    // A contactor that should be open reads closed takes precedence: it is
    // the case that could short two phases if another one closes.
    char unexpected = firstClosedExcept(activePhase);

    if (unexpected != 'N')
        latchFault(RelayFault::UnexpectedOn, unexpected);
    else if (activePhase != 'N')
        latchFault(RelayFault::DroppedOut, activePhase);

    if (faultActive())
        Serial.println("[FAULT] " + faultReason());
}

// Clears a latched fault if the feedback now matches the commanded phase.
// Does not switch relays. Returns false (fault kept) if it still disagrees.
inline bool clearFault()
{
    if (!verifyPhaseFeedback(activePhase))
        return false;
    relayFault() = RelayFaultState();
    return true;
}

inline void printRelayStatus()
{
    Serial.println();
    Serial.println("========== SWAPPER STATUS ==========");

    Serial.print("Active Phase: ");
    Serial.println(activePhase);

    Serial.print("R Relay: ");
    Serial.println(digitalRead(RELAY_R_PIN) == LOW ? "ON" : "OFF");
    Serial.print("Y Relay: ");
    Serial.println(digitalRead(RELAY_Y_PIN) == LOW ? "ON" : "OFF");
    Serial.print("B Relay: ");
    Serial.println(digitalRead(RELAY_B_PIN) == LOW ? "ON" : "OFF");

    Serial.print("R Feedback: ");
    Serial.println(feedbackR_ON() ? "ON" : "OFF");
    Serial.print("Y Feedback: ");
    Serial.println(feedbackY_ON() ? "ON" : "OFF");
    Serial.print("B Feedback: ");
    Serial.println(feedbackB_ON() ? "ON" : "OFF");

    Serial.print("Fault: ");
    Serial.println(faultActive() ? faultReason() : String("none"));

    Serial.println("====================================");
}
