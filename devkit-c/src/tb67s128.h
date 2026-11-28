#pragma once

#include <Arduino.h>

// Pin-level interface to the TB67S128FTG in CLK (STEP/DIR) mode: standby,
// output enable, microstep select and the LO0/LO1 error flags. It holds no
// policy; the controller decides when the outputs may be enabled. STEP/DIR
// belong to StepperEngine.
class TB67S128 {
 public:
  struct Pins {
    uint8_t nStandby, enable, mode0, mode1, mode2, lo0, lo1;
  };

  // LO0/LO1 decode, datasheet section 11.1. All faults latch in the driver
  // (outputs off) until a standby cycle or a VM power cycle.
  enum class Fault : uint8_t {
    None,             // LO0 Hi-Z, LO1 Hi-Z
    OpenLoad,         // LO0 Hi-Z, LO1 L   (OPD)
    OverCurrent,      // LO0 L,    LO1 Hi-Z (ISD)
    ThermalShutdown,  // LO0 L,    LO1 L   (TSD)
  };

  explicit TB67S128(const Pins &pins) : pins_(pins) {}

  // Configures the pins with the driver in standby and outputs disabled.
  void begin(uint8_t stepMode);

  void setAwake(bool awake);  // false = standby (also forces outputs off)
  void setOutputs(bool enabled);
  void setStepMode(uint8_t mode);  // 0 = full ... 7 = 1/128

  bool awake() const { return awake_; }
  bool outputsEnabled() const { return outputsEnabled_; }
  uint8_t stepMode() const { return stepMode_; }

  // Instantaneous, undebounced flag state. Always reads None in standby.
  Fault readFault() const;

  static const char *faultName(Fault f);

 private:
  Pins pins_;
  bool awake_ = false;
  bool outputsEnabled_ = false;
  uint8_t stepMode_ = 0;
};
