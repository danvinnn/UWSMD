#pragma once

#include <Arduino.h>

#include "config.h"

// Conversions between motor current limit, VREF and MCP4725 code.
namespace CurrentLimit {

inline float vrefForCode(uint16_t code) { return code * DAC_VDD_VOLTS / 4095.0f; }
inline float ampsForCode(uint16_t code) { return vrefForCode(code) * CURRENT_PER_VREF; }

inline uint16_t codeForAmps(float amps) {
  long code = lroundf(amps / CURRENT_PER_VREF / DAC_VDD_VOLTS * 4095.0f);
  return uint16_t(constrain(code, 0L, 4095L));
}

// Strict check for user requests.
inline bool validRequest(float amps) {
  return amps >= MIN_CURRENT_AMPS && amps <= MAX_CURRENT_AMPS;  // false for NaN
}

// Loose check for stored codes: one that rounds to e.g. 0.499 A still counts.
inline bool validStored(uint16_t code) {
  float amps = ampsForCode(code);
  return amps >= MIN_CURRENT_AMPS - 0.005f && amps <= MAX_CURRENT_AMPS + 0.005f;
}

}  // namespace CurrentLimit
