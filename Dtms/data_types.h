#pragma once

#include <math.h>

// Current-transformer ratio applied to current / power / energy.
// Override at build time with -DCT_RATIO=... if a site uses different CTs.
#ifndef CT_RATIO
#define CT_RATIO 40.0f
#endif

struct PZEMData
{
  float voltage;
  float current;
  float power;
  float energy;
  float frequency;
  float pf;
  bool  valid;   // false when the meter did not answer on the last read cycle
};

inline float safeValue(float value)
{
  return isnan(value) ? 0.0f : value;
}
