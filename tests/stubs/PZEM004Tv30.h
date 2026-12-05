// PZEM-004T v3 stand-in. Each voltage() read costs one Modbus transaction
// (~30 ms at 9600 baud) of virtual time. Tests set pzemSim().voltage to NAN
// to simulate a meter that is not answering (unpowered).
#pragma once
#include "Arduino.h"

struct PzemSim { float voltage = 230.0f; float power = 100.0f; };
inline PzemSim &pzemSim() { static PzemSim s; return s; }

class PZEM004Tv30 {
 public:
  PZEM004Tv30(HardwareSerial &, uint8_t, uint8_t, uint8_t = 0xF8) {}
  float voltage() { delay(30); return pzemSim().voltage; }
  float current() { return std::isnan(pzemSim().voltage) ? NAN : 0.5f; }
  float power() { return std::isnan(pzemSim().voltage) ? NAN : pzemSim().power; }
  float energy() { return std::isnan(pzemSim().voltage) ? NAN : 1.0f; }
  float frequency() { return std::isnan(pzemSim().voltage) ? NAN : 50.0f; }
  float pf() { return std::isnan(pzemSim().voltage) ? NAN : 0.95f; }
  bool setAddress(uint8_t) { return true; }
};
