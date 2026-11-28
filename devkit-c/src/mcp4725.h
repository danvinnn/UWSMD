#pragma once

#include <Arduino.h>
#include <Wire.h>

// Minimal MCP4725 12-bit I2C DAC driver.
class MCP4725 {
 public:
  // Probes `preferred` first, then 0x60..0x67. Returns false if nothing ACKs.
  bool begin(TwoWire &wire, uint8_t preferred = 0x60);

  // Sets the output (0..4095). With `persist`, also writes the DAC EEPROM so the
  // value is restored at power-up (EEPROM has ~1M write cycles; use sparingly).
  bool write(uint16_t code, bool persist = false);

  // Reads back the DAC register and the EEPROM-stored power-up value.
  bool read(uint16_t &dacCode, uint16_t &eepromCode);

  uint8_t address() const { return addr_; }
  uint16_t code() const { return code_; }

 private:
  bool probe(uint8_t addr);

  TwoWire *wire_ = nullptr;
  uint8_t addr_ = 0;
  uint16_t code_ = 0;
};
