#include "mcp4725.h"

namespace {
constexpr uint8_t CMD_WRITE_DAC_EEPROM = 0x60;  // C2..C0 = 011, PD = 00
constexpr uint8_t STATUS_RDY = 0x80;            // EEPROM write complete
constexpr uint32_t EEPROM_TIMEOUT_MS = 100;     // datasheet max write time is 50 ms
}  // namespace

bool MCP4725::probe(uint8_t addr) {
  wire_->beginTransmission(addr);
  return wire_->endTransmission() == 0;
}

bool MCP4725::begin(TwoWire &wire, uint8_t preferred) {
  wire_ = &wire;
  if (probe(preferred)) {
    addr_ = preferred;
    return true;
  }
  for (uint8_t a = 0x60; a <= 0x67; a++) {
    if (probe(a)) {
      addr_ = a;
      return true;
    }
  }
  addr_ = 0;
  return false;
}

bool MCP4725::write(uint16_t code, bool persist) {
  if (!addr_) return false;
  code = min<uint16_t>(code, 4095);

  wire_->beginTransmission(addr_);
  if (persist) {
    wire_->write(CMD_WRITE_DAC_EEPROM);
    wire_->write(uint8_t(code >> 4));
    wire_->write(uint8_t((code & 0x0F) << 4));
  } else {
    // Fast mode write: C2,C1 = 00, PD = 00, then 12 data bits.
    wire_->write(uint8_t((code >> 8) & 0x0F));
    wire_->write(uint8_t(code & 0xFF));
  }
  if (wire_->endTransmission() != 0) return false;
  code_ = code;

  if (persist) {
    uint32_t start = millis();
    while (millis() - start < EEPROM_TIMEOUT_MS) {
      if (wire_->requestFrom(addr_, uint8_t(1)) == 1 && (wire_->read() & STATUS_RDY)) return true;
      delay(2);
    }
    return false;
  }
  return true;
}

bool MCP4725::read(uint16_t &dacCode, uint16_t &eepromCode) {
  if (!addr_) return false;
  // Read format: status, DAC hi, DAC lo, EEPROM hi, EEPROM lo.
  if (wire_->requestFrom(addr_, uint8_t(5)) != 5) return false;
  uint8_t b[5];
  for (auto &x : b) x = wire_->read();
  dacCode = (uint16_t(b[1]) << 4) | (b[2] >> 4);
  eepromCode = (uint16_t(b[3] & 0x0F) << 8) | b[4];
  return true;
}
