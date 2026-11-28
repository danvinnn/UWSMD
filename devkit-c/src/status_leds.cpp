#include "status_leds.h"

#include "config.h"

namespace StatusLeds {
namespace {

using Fault = TB67S128::Fault;

constexpr uint8_t PINS[3] = {PIN_LED1, PIN_LED2, PIN_LED3};

void set(uint8_t pin, bool on) { digitalWrite(pin, on == LED_ACTIVE_HIGH ? HIGH : LOW); }

// `n` 200 ms pulses 200 ms apart, then a 1 s gap.
bool blinkCode(uint32_t t, uint8_t n) {
  const uint32_t burst = n * 400u;
  const uint32_t p = t % (burst + 1000u);
  return p < burst && p % 400u < 200u;
}

bool lit(Pattern p, uint32_t t) {
  switch (p) {
    case Pattern::On: return true;
    case Pattern::Heartbeat: return t % 1000 < 100;
    case Pattern::FastBlink: return t % 250 < 125;
    case Pattern::Flicker: return (t / 50) % 2;  // 10 Hz
    case Pattern::SlowBlink: return t % 1000 < 500;
    case Pattern::Code1: return blinkCode(t, 1);
    case Pattern::Code2: return blinkCode(t, 2);
    case Pattern::Code3: return blinkCode(t, 3);
    default: return false;
  }
}

}  // namespace

Patterns patternsFor(const Controller::Status &s, bool portalActive) {
  Patterns p;
  p.led[0] = portalActive ? Pattern::FastBlink : s.awake ? Pattern::On : Pattern::Heartbeat;
  p.led[1] = !s.outputsEnabled ? Pattern::Off : s.moving ? Pattern::Flicker : Pattern::On;
  // Any latched driver fault (OPD, ISD or TSD) holds LED3 solid on; the HMI
  // names which one. The blink codes stay defined but are not used.
  if (s.fault != Fault::None) p.led[2] = Pattern::On;
  else p.led[2] = (!s.dacOk || !s.currentSet) ? Pattern::SlowBlink : Pattern::Off;
  return p;
}

const char *patternName(Pattern p) {
  switch (p) {
    case Pattern::On: return "on";
    case Pattern::Heartbeat: return "heartbeat";
    case Pattern::FastBlink: return "fast";
    case Pattern::Flicker: return "flicker";
    case Pattern::SlowBlink: return "slow";
    case Pattern::Code1: return "code1";
    case Pattern::Code2: return "code2";
    case Pattern::Code3: return "code3";
    default: return "off";
  }
}

void begin() {
  for (uint8_t pin : PINS) {
    pinMode(pin, OUTPUT);
    set(pin, false);
  }
}

void update(const Patterns &p) {
  const uint32_t t = millis();
  for (int i = 0; i < 3; i++) set(PINS[i], lit(p.led[i], t));
}

}  // namespace StatusLeds
