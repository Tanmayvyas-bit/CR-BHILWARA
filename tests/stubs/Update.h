// OTA flash stand-in: records exactly what would be written to the partition.
#pragma once
#include "Arduino.h"
#define U_FLASH 0

class UpdateClass {
 public:
  std::vector<uint8_t> image;
  size_t expected = 0;
  bool open = false;
  bool committed = false;
  int begins = 0;   // number of full-image attempts

  bool begin(size_t size = 0, int = U_FLASH) {
    image.clear(); expected = size; open = true; committed = false; begins++;
    return true;
  }
  size_t write(uint8_t *d, size_t len) { image.insert(image.end(), d, d + len); return len; }
  bool end(bool = false) { open = false; committed = image.size() == expected; return committed; }
  void abort() { open = false; }
  bool hasError() { return false; }
  uint8_t getError() { return 0; }
};
extern UpdateClass Update;
