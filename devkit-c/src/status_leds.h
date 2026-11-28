#pragma once

#include "controller.h"

// LED1 status: heartbeat blink in standby, solid when the driver is awake,
//              fast blink while the Wi-Fi setup portal is open.
// LED2 motion: on while outputs are enabled, flickers while moving.
// LED3 fault:  solid on while a driver fault is latched (open load, overcurrent
//              or thermal); slow blink when no current is set or the DAC is
//              missing; off otherwise.
//
// The patterns are named so the HMI can render the same thing.
namespace StatusLeds {

enum class Pattern : uint8_t { Off, On, Heartbeat, FastBlink, Flicker, SlowBlink, Code1, Code2, Code3 };

struct Patterns {
  Pattern led[3];
};

Patterns patternsFor(const Controller::Status &s, bool portalActive);
const char *patternName(Pattern p);

void begin();
void update(const Patterns &p);  // call every loop

}  // namespace StatusLeds
