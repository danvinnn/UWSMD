#pragma once

#include <Arduino.h>

// Step/dir pulse generator with trapezoidal acceleration.
//
// A hardware timer ISR toggles STEP (integer-only work, exact position counting,
// hard stop on the target). A 1 kHz planner task computes the speed ramp and
// feeds the ISR its half-period. All units are microsteps.
namespace StepperEngine {

void begin(uint8_t stepPin, uint8_t dirPin);

void setMaxSpeed(float stepsPerSec);
void setAcceleration(float stepsPerSec2);
float maxSpeed();
float acceleration();

void moveTo(int32_t absolute);   // position mode
void move(int32_t relative);     // position mode, relative to current target
void run(float stepsPerSec);     // velocity mode, signed; 0 = ramp down and stop
void stop();                     // decelerate to rest
void emergencyStop();            // stop pulses immediately (may lose steps at speed)

void setPosition(int32_t pos);   // only while stopped; returns silently otherwise
int32_t position();
int32_t target();
float speed();                   // current signed speed, steps/s
bool isRunning();

}  // namespace StepperEngine
