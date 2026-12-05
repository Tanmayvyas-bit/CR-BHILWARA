#pragma once

#include <PZEM004Tv30.h>
#include "firmware.h"
#include "data_types.h"  // CT_RATIO

extern HardwareSerial SerialPZEM_N;
extern PZEM004Tv30 pzemN;

extern float voltage, current, power, energy, frequency, pf;
extern bool meterValid;

inline void initLocalPZEM()
{
  SerialPZEM_N.begin(9600, SERIAL_8N1, PZEM_RX_PIN, PZEM_TX_PIN);
}

// Reads the PZEM on the switched output.
//
// The PZEM is powered from the output it measures, so it stops answering
// whenever all phases are off or the selected phase has no supply. After
// PZEM_MAX_FAILED_READS failed reads in a row the readings are set to 0 and
// meterValid to false, so the dashboard shows the output as dead instead of
// repeating the last values. A single failed read keeps the last values, so
// one noisy frame does not look like a power loss.
inline void readMeter(PZEM004Tv30 &pzem,
                      float &V, float &I, float &P, float &E,
                      float &F, float &PF)
{
  static int failedReads = 0;

  float rawV = pzem.voltage();

  if (isnan(rawV) || rawV <= 0)
  {
    if (++failedReads >= PZEM_MAX_FAILED_READS)
    {
      failedReads = PZEM_MAX_FAILED_READS;
      V = I = P = F = PF = 0;   // energy keeps its last value: it is a counter
      meterValid = false;
    }
    return;
  }

  failedReads = 0;

  float rawI = pzem.current();
  float rawP = pzem.power();
  float rawE = pzem.energy();
  float rawF = pzem.frequency();
  float rawPF = pzem.pf();

  V = rawV;
  I = isnan(rawI) ? 0 : rawI * CT_RATIO;
  P = isnan(rawP) ? 0 : rawP * CT_RATIO;
  if (!isnan(rawE)) E = rawE * CT_RATIO;
  F = isnan(rawF) ? 0 : rawF;
  PF = isnan(rawPF) ? 0 : rawPF;

  meterValid = true;
}
