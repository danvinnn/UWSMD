#pragma once

#include <Arduino.h>

#include "drive_model.h"
#include "result.h"

// Linear axis on top of StepperEngine: mm units, soft limits, a manual home
// reference, hold-to-jog with a dead-man timeout and a latched E-stop. All
// motion (serial console and HMI) goes through here.
//
// Reference: the stage has no home switch. The axis is "homed" once the user
// jogs to the reference mark and sets home there. It loses its reference at
// power-up, on a driver fault and on an E-stop while moving (steps may be lost).
// Absolute moves need a reference. Without one, relative moves are limited to
// one stroke length and jogs are unbounded (dead-man protected).
namespace Axis {

struct Settings {
  float leadMm;              // carriage travel per screw revolution
  uint16_t fullStepsPerRev;  // 200 = 1.8 deg motor
  float strokeMm;            // soft-limit window is [0, strokeMm] once homed
  float maxSpeed;            // mm/s, for moves
  float accel;               // mm/s^2
  uint8_t stepMode;          // 0 = full ... 7 = 1/128
  bool softLimits;
};

void begin();  // load settings from NVS and apply them
void poll();   // jog dead-man and reference bookkeeping; call every loop

const Settings &settings();
Result applySettings(const Settings &s);  // validates, applies and stores
// Axis settings together with the drive setup (supply voltage, load). Move
// speed and acceleration above the drive limits are lowered to them.
Result applyAll(const Settings &s, const DriveModel::Setup &d);
uint32_t settingsVersion();  // increments on every change, and when the current changes

// Drive setup and the limits it gives at the present current. While a supply
// voltage is set, every move and jog runs at or below these limits.
const DriveModel::Setup &drive();
DriveModel::Limits limits();

float stepsPerMm();
float speedCap();  // highest usable speed in mm/s at the current step mode

Result moveToMm(float mm);
Result moveByMm(float mm);
Result moveToSteps(int32_t steps);
Result moveBySteps(int32_t steps);
Result runSteps(float stepsPerSec);  // console `run`; bounded by soft limits when homed
Result jog(int8_t dir, float mmPerSec);  // repeat at least every JOG_TIMEOUT_MS while held
void jogStop();
void stop();  // decelerate

void estop();     // stop pulses at once and latch; motion refused until reset()
Result reset();   // clears the E-stop latch and any driver fault
bool estopped();

Result setHome();  // current position becomes 0 mm (while stopped)
bool homed();

Result setStepMode(uint8_t mode);      // rescales the position, keeps the reference
Result setMaxSpeedSteps(float sps);    // console helpers in microstep units
Result setAccelSteps(float sps2);

float positionMm();
float targetMm();
float speedMms();
bool jogging();

}  // namespace Axis
