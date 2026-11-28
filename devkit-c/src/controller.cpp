#include "controller.h"

#include <Wire.h>

#include "config.h"
#include "current_limit.h"
#include "events.h"
#include "mcp4725.h"
#include "stepper_engine.h"

namespace Controller {
namespace {

using Fault = TB67S128::Fault;
using Events::Level;
using namespace CurrentLimit;

TB67S128 driver({PIN_NSTBY, PIN_ENABLE, PIN_MODE0, PIN_MODE1, PIN_MODE2, PIN_LO0, PIN_LO1});
MCP4725 dac;
bool dacOk = false;
bool currentSet = false;
uint16_t activeCode = 0;  // last code written to the DAC register
uint16_t storedCode = 0;  // DAC EEPROM (power-up) code

Fault latchedFault = Fault::None;
Fault faultCandidate = Fault::None;  // debounce state
uint32_t faultCandidateSince = 0;

const char *faultCode(Fault f) {
  switch (f) {
    case Fault::OpenLoad: return "opd";
    case Fault::OverCurrent: return "isd";
    case Fault::ThermalShutdown: return "tsd";
    default: return "";
  }
}

// At power-up the MCP4725 outputs its EEPROM value. Accept it if it is a valid
// motor current (set by a previous `current` command); otherwise park VREF at
// the minimum and wait for the user to request a current.
void restoreCurrentFromDac() {
  uint16_t dacCode, eepromCode;
  if (!dac.read(dacCode, eepromCode)) {
    Events::post(Level::Warn, "dac", "Cannot read MCP4725");
    activeCode = codeForAmps(MIN_CURRENT_AMPS);
    dac.write(activeCode);
    return;
  }
  storedCode = eepromCode;
  if (validStored(eepromCode)) {
    if (dacCode != eepromCode) dac.write(eepromCode);
    activeCode = eepromCode;
    currentSet = true;
    Events::post(Level::Info, "", "Stored current limit %.3f A (VREF %.3f V)",
                 ampsForCode(eepromCode), vrefForCode(eepromCode));
  } else {
    activeCode = codeForAmps(MIN_CURRENT_AMPS);
    dac.write(activeCode);
    Events::post(Level::Warn, "noi", "No valid stored motor current; set %.1f to %.1f A",
                 MIN_CURRENT_AMPS, MAX_CURRENT_AMPS);
  }
}

// I2C bus recovery. A device left in the middle of a read holds SDA low and
// waits for clock pulses. Up to 9 pulses on SCL let it finish the byte and
// release SDA; a STOP condition then resets its bus state. Runs with the I2C
// peripheral detached. Returns true when SDA ends up high (bus usable).
bool wireStarted = false;
uint32_t lastDacTry = 0;
uint8_t dacTries = 0;
bool reportedStuck = false;

bool recoverBus() {
  if (wireStarted) {
    Wire.end();
    wireStarted = false;
  }
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SCL, HIGH);
  delayMicroseconds(10);

  const bool wasStuck = digitalRead(PIN_SDA) == LOW;
  for (int i = 0; i < 9 && digitalRead(PIN_SDA) == LOW; i++) {
    digitalWrite(PIN_SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(PIN_SCL, HIGH);
    delayMicroseconds(10);
  }

  // STOP: SDA goes low to high while SCL is high.
  pinMode(PIN_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SDA, LOW);
  delayMicroseconds(10);
  digitalWrite(PIN_SCL, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_SDA, HIGH);
  delayMicroseconds(10);
  pinMode(PIN_SDA, INPUT_PULLUP);
  delayMicroseconds(10);

  const bool released = digitalRead(PIN_SDA) == HIGH;
  // Logged only on a change, so a long stuck period does not flood the event log.
  if (wasStuck && released) {
    Events::post(Level::Info, "i2c", "I2C SDA was held low; bus freed by clock pulses");
    reportedStuck = false;
  } else if (!released && !reportedStuck) {
    Events::post(Level::Warn, "i2c", "I2C SDA held low; DAC unreachable, retrying");
    reportedStuck = true;
  }
  return released;
}

// Frees the bus, then looks for the DAC. Skips the address search while SDA is
// still held low, so a stuck bus does not stall the loop on I2C timeouts.
bool findDac() {
  const bool busFree = recoverBus();
  Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ_HZ);
  wireStarted = true;
  return busFree && dac.begin(Wire, DAC_DEFAULT_ADDR);
}

// Called from poll() while the DAC is missing.
void retryDac() {
  const uint32_t now = millis();
  if (now - lastDacTry < DAC_RETRY_MS) return;
  lastDacTry = now;
  dacTries++;
  if (!findDac()) return;
  dacOk = true;
  Events::post(Level::Info, "dac", "MCP4725 found at 0x%02X after %u retries", dac.address(), dacTries);
  restoreCurrentFromDac();
}

}  // namespace

void beginPins() { driver.begin(BOOT_STEP_MODE); }

void begin() {
  StepperEngine::begin(PIN_STEP, PIN_DIR);
  StepperEngine::setMaxSpeed(DEFAULT_MAX_SPEED);
  StepperEngine::setAcceleration(DEFAULT_ACCEL);

  dacOk = findDac();
  lastDacTry = millis();
  if (dacOk) {
    Serial.printf("MCP4725 found at 0x%02X\n", dac.address());
    restoreCurrentFromDac();
  } else {
    Events::post(Level::Alarm, "dac",
                 "MCP4725 not found on I2C; outputs locked off, retrying every %lu s",
                 (unsigned long)(DAC_RETRY_MS / 1000));
  }

  // Wake with outputs still disabled; motion commands (or `en`) enable them
  // once a valid current is set.
  setAwake(true);
}

// The driver has already shut its outputs off by the time LO0/LO1 assert. The
// firmware stops the step generator (so the position counter does not keep
// running), drops ENABLE and latches the fault until `clear` or `sleep`.
void poll() {
  if (!dacOk) retryDac();
  if (!driver.awake()) return;  // flags read normal in standby
  const Fault f = driver.readFault();
  const uint32_t now = millis();
  if (f != faultCandidate) {
    faultCandidate = f;
    faultCandidateSince = now;
    return;
  }
  if (f == Fault::None || latchedFault != Fault::None) return;
  if (now - faultCandidateSince < FAULT_DEBOUNCE_MS) return;

  latchedFault = f;
  StepperEngine::emergencyStop();
  driver.setOutputs(false);
  Events::post(Level::Alarm, faultCode(f), "Driver fault: %s. Motor stopped, outputs disabled",
               TB67S128::faultName(f));
}

Status status() {
  return {dacOk,
          currentSet,
          driver.awake(),
          driver.outputsEnabled(),
          StepperEngine::isRunning(),
          latchedFault,
          ampsForCode(activeCode),
          ampsForCode(storedCode),
          vrefForCode(activeCode),
          activeCode};
}

// Rejects (rather than clamps) values outside the supported range, verifies
// the DAC by read-back, and stores the code in the DAC EEPROM when it differs
// from what is already stored.
Result setCurrent(float amps) {
  if (!dacOk) return Result::fail("DAC not found; VREF cannot be set");
  if (StepperEngine::isRunning()) return Result::fail("stop the motor before changing current");
  if (!validRequest(amps))
    return Result::fail(strf("current must be %.2f to %.2f A", MIN_CURRENT_AMPS, MAX_CURRENT_AMPS));
  const uint16_t code = codeForAmps(amps);

  uint16_t dacCode, eepromCode;
  const bool persist = !dac.read(dacCode, eepromCode) || eepromCode != code;
  if (!dac.write(code, persist) || !dac.read(dacCode, eepromCode) || dacCode != code ||
      (persist && eepromCode != code)) {
    currentSet = false;
    disableOutputs();  // VREF state is unknown; do not drive the motor
    Events::post(Level::Alarm, "dacw", "DAC write/verify failed; outputs disabled");
    return Result::fail("DAC write/verify failed; outputs disabled");
  }
  activeCode = code;
  storedCode = eepromCode;
  currentSet = true;
  return Result::okay(strf("current limit %.3f A (VREF %.3f V, DAC code %u)%s", ampsForCode(code),
                           vrefForCode(code), code, persist ? ", saved" : ""));
}

Result enableOutputs() {
  if (latchedFault != Fault::None)
    return Result::fail(strf("driver fault latched: %s; reset first", TB67S128::faultName(latchedFault)));
  if (!dacOk || !currentSet)
    return Result::fail(
        strf("set the motor current first (%.1f to %.1f A)", MIN_CURRENT_AMPS, MAX_CURRENT_AMPS));
  if (!driver.awake()) setAwake(true);
  if (!driver.outputsEnabled()) driver.setOutputs(true);
  return Result::okay("outputs enabled");
}

void disableOutputs() {
  StepperEngine::emergencyStop();
  driver.setOutputs(false);
}

// Entering standby clears the driver's latched faults, so the software latch
// is cleared too. If the fault persists, poll() latches it again after waking.
void setAwake(bool awake) {
  if (!awake) StepperEngine::emergencyStop();
  driver.setAwake(awake);
  if (!awake) latchedFault = Fault::None;
  faultCandidate = Fault::None;
}

void clearFault() {
  setAwake(false);
  delay(STBY_CLEAR_MS);
  setAwake(true);
}

void setStepMode(uint8_t mode) { driver.setStepMode(mode); }
uint8_t stepMode() { return driver.stepMode(); }

String describeCurrent() {
  if (!dacOk) return "DAC: not found";
  uint16_t dacCode, eepromCode;
  if (!dac.read(dacCode, eepromCode)) return "DAC: read failed";
  return strf("current limit %.3f A (VREF %.3f V, DAC @0x%02X code %u, stored %u)%s",
              ampsForCode(dacCode), vrefForCode(dacCode), dac.address(), dacCode, eepromCode,
              currentSet ? "" : " - NOT SET");
}

String describeDrive() {
  return strf("driver: %s, outputs %s, mode %u (1/%u step), fault: %s",
              driver.awake() ? "awake" : "standby",
              driver.outputsEnabled() ? "enabled" : "disabled", driver.stepMode(),
              1u << driver.stepMode(), TB67S128::faultName(latchedFault));
}

}  // namespace Controller
