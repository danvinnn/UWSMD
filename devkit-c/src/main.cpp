// ESP32-DevKitC firmware: TB67S128FTG stepper driver + MCP4725 DAC (sets VREF)
// driving a 100 mm SFU1605 ball-screw stage, controlled over Wi-Fi by the
// Electron HMI in hmi/ or over USB serial.
//
// The driver's VREF trimmer is removed; the MCP4725 alone sets VREF, and so the
// motor current limit. The user requests a current (0.5-2.0 A) and the firmware
// converts it to VREF, writes the DAC, verifies it, and stores it in the DAC
// EEPROM so the same VREF is present at the next power-up.
//
// Modules:
//   tb67s128        driver pins: standby, enable, microstep mode, LO0/LO1 faults
//   mcp4725         DAC I2C driver
//   current_limit   current <-> VREF <-> DAC code
//   stepper_engine  timer-ISR STEP/DIR generator with trapezoidal ramps
//   controller      drive interlocks, fault latch, current control
//   axis            mm units, soft limits, home reference, jog, E-stop
//   events          event log -> Serial + HMI
//   net             Wi-Fi + setup portal + mDNS
//   hmi_server      WebSocket link to the HMI (PIN pairing)
//   status_leds     LED1 status, LED2 motion, LED3 fault
//   console         serial commands (115200 baud; type `help`)

#include <Arduino.h>

#include "axis.h"
#include "config.h"
#include "console.h"
#include "controller.h"
#include "hmi_server.h"
#include "net.h"
#include "status_leds.h"

void setup() {
  // Hold the driver in standby with outputs off while everything is configured.
  Controller::beginPins();
  StatusLeds::begin();

  Serial.begin(115200);
  delay(200);
  Serial.println("\nTB67S128FTG + MCP4725 linear axis controller, fw " FW_VERSION);

  Controller::begin();
  Axis::begin();
  HmiServer::begin();
  Net::begin(HmiServer::pin());
  Console::printHelp();
}

void loop() {
  Console::poll();
  Controller::poll();
  Axis::poll();
  Net::loop();
  HmiServer::loop();
  StatusLeds::update(
      StatusLeds::patternsFor(Controller::status(), Net::state() == Net::State::Portal));
  delay(1);
}
