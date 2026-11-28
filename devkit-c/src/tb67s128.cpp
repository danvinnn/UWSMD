#include "tb67s128.h"

#include "config.h"

void TB67S128::begin(uint8_t stepMode) {
  pinMode(pins_.nStandby, OUTPUT);
  pinMode(pins_.enable, OUTPUT);
  pinMode(pins_.mode0, OUTPUT);
  pinMode(pins_.mode1, OUTPUT);
  pinMode(pins_.mode2, OUTPUT);
  pinMode(pins_.lo0, INPUT);  // pulled up on the carrier
  pinMode(pins_.lo1, INPUT);
  digitalWrite(pins_.nStandby, LOW);
  digitalWrite(pins_.enable, LOW);
  awake_ = false;
  outputsEnabled_ = false;
  setStepMode(stepMode);
}

void TB67S128::setAwake(bool awake) {
  if (!awake) {
    setOutputs(false);
    digitalWrite(pins_.nStandby, LOW);
  } else {
    digitalWrite(pins_.nStandby, HIGH);
    delay(STBY_WAKE_MS);
  }
  awake_ = awake;
}

void TB67S128::setOutputs(bool enabled) {
  digitalWrite(pins_.enable, enabled ? HIGH : LOW);
  outputsEnabled_ = enabled;
}

void TB67S128::setStepMode(uint8_t mode) {
  stepMode_ = mode & 0x7;
  digitalWrite(pins_.mode0, (stepMode_ & 0x1) ? HIGH : LOW);
  digitalWrite(pins_.mode1, (stepMode_ & 0x2) ? HIGH : LOW);
  digitalWrite(pins_.mode2, (stepMode_ & 0x4) ? HIGH : LOW);
}

TB67S128::Fault TB67S128::readFault() const {
  const bool lo0 = digitalRead(pins_.lo0) == LOW;
  const bool lo1 = digitalRead(pins_.lo1) == LOW;
  if (lo0 && lo1) return Fault::ThermalShutdown;
  if (lo0) return Fault::OverCurrent;
  if (lo1) return Fault::OpenLoad;
  return Fault::None;
}

const char *TB67S128::faultName(Fault f) {
  switch (f) {
    case Fault::OpenLoad: return "open load (OPD)";
    case Fault::OverCurrent: return "overcurrent (ISD)";
    case Fault::ThermalShutdown: return "thermal shutdown (TSD)";
    default: return "none";
  }
}
