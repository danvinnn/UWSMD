#pragma once

#include <Arduino.h>

// Speed and acceleration limits from the motor supply voltage, the current
// limit, and the motor, screw and load data in config.h.
//
// Speed: the driver must push the set current through each coil every step.
// Per phase, the supply has to cover the resistive drop, the back EMF and the
// inductive reactance:  V^2 = (I R + Ke w)^2 + (p w L I)^2,  with w the rotor
// speed in rad/s, p = full steps per rev / 4 (50 pole pairs for a 1.8 deg
// motor) and Ke = holding torque / (sqrt 2 x rated current). Solving for w
// gives the "corner" speed. Above it the current falls short of the limit:
// torque drops and the driver can report OPEN LOAD. The recommended speed
// keeps a margin below the corner.
//
// Acceleration: usable torque (rated torque scaled by the current, times a
// margin) minus the static load torque (gravity when vertical, rail friction),
// divided by the inertia seen at the motor (rotor, screw, load through the
// lead). The mirror of this code for the HMI preview is
// hmi/renderer/drive_model.js; keep both in step.
namespace DriveModel {

struct Setup {
  float supplyV;  // 0 = not entered yet (no limits applied)
  float loadKg;   // payload on the carriage
  bool vertical;  // axis lifts the load against gravity
};

struct Limits {
  bool known;        // supply entered and a current set
  float cornerMms;   // estimated speed where the current stops reaching the limit
  float speedMms;    // recommended maximum move and jog speed
  float accelMms2;   // recommended maximum acceleration
  float torqueNm;    // usable motor torque counted on
  float loadNm;      // static torque the load needs
  bool canHold;      // usable torque covers the static load
};

Limits compute(const Setup &s, float amps, float leadMm, uint16_t fullStepsPerRev);

}  // namespace DriveModel
