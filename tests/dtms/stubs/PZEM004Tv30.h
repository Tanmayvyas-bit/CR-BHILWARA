// PZEM-004T v3 stand-in. Each voltage() read costs one Modbus transaction
// (~30 ms at 9600 baud) of virtual time.
#pragma once
#include "Arduino.h"

class PZEM004Tv30 {
 public:
  PZEM004Tv30(HardwareSerial &, uint8_t, uint8_t, uint8_t = 0xF8) {}
  float voltage() { delay(30); return 230.0f; }
  float current() { return 0.5f; }
  float power() { return 100.0f; }
  float energy() { return 1.0f; }
  float frequency() { return 50.0f; }
  float pf() { return 0.95f; }
  bool setAddress(uint8_t) { return true; }
};
