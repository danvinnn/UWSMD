#pragma once

#include <Arduino.h>

#include "result.h"
#include "tb67s128.h"

// Drive-level policy: owns the TB67S128 and the MCP4725 and enforces the
// interlocks. Outputs are enabled only when a valid current is on VREF and no
// driver fault is latched. Commands return a Result; asynchronous conditions
// (faults) are posted to Events.
namespace Controller {

struct Status {
  bool dacOk;
  bool currentSet;  // a valid, user-requested current is on VREF
  bool awake;
  bool outputsEnabled;
  bool moving;
  TB67S128::Fault fault;  // latched fault, None if clear
  float amps;             // current limit on VREF now (from the last DAC write)
  float storedAmps;       // power-up value in the DAC EEPROM
  float vref;
  uint16_t dacCode;
};

void beginPins();  // first thing at boot: driver to standby, outputs off
void begin();      // stepper engine, I2C/DAC, restore current, wake driver
void poll();       // fault monitor; call every loop

Status status();

Result setCurrent(float amps);  // refused while moving
Result enableOutputs();         // checks the interlocks first; wakes the driver if needed
void disableOutputs();          // emergency-stops the step generator first
void setAwake(bool awake);
void clearFault();              // standby cycle; leaves outputs disabled

void setStepMode(uint8_t mode);
uint8_t stepMode();

String describeCurrent();
String describeDrive();

}  // namespace Controller
