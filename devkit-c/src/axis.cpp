#include "axis.h"

#include <Preferences.h>

#include "config.h"
#include "controller.h"
#include "events.h"
#include "stepper_engine.h"

namespace Axis {
namespace {

using Events::Level;

Settings cfg = {AXIS_DEFAULT_LEAD_MM,  AXIS_DEFAULT_FULL_STEPS, AXIS_DEFAULT_STROKE_MM,
                AXIS_DEFAULT_SPEED_MMS, AXIS_DEFAULT_ACCEL_MMS2, BOOT_STEP_MODE,
                true};
uint32_t version = 1;
DriveModel::Setup driveCfg = {0, 0, false};
float lastAmps = -1;  // current the published limits were based on

bool isHomed = false;
bool isEstopped = false;
bool positionMode = false;  // last motion command was a position move
bool isJogging = false;
uint32_t jogDeadline = 0;
TB67S128::Fault lastFault = TB67S128::Fault::None;

float spm() { return cfg.fullStepsPerRev * float(1u << cfg.stepMode) / cfg.leadMm; }
int32_t toSteps(float mm) { return int32_t(lroundf(mm * spm())); }
float toMm(int32_t steps) { return steps / spm(); }
int32_t strokeSteps() { return toSteps(cfg.strokeMm); }
bool limitsActive() { return isHomed && cfg.softLimits; }

void save() {
  Preferences p;
  if (!p.begin("axis", false)) return;
  p.putBytes("cfg", &cfg, sizeof cfg);
  p.end();
}

void load() {
  Preferences p;
  if (!p.begin("axis", true)) return;
  Settings s;
  if (p.getBytesLength("cfg") == sizeof s && p.getBytes("cfg", &s, sizeof s) == sizeof s)
    cfg = s;
  DriveModel::Setup d;
  if (p.getBytesLength("drive") == sizeof d && p.getBytes("drive", &d, sizeof d) == sizeof d)
    driveCfg = d;
  p.end();
}

void saveDrive() {
  Preferences p;
  if (!p.begin("axis", false)) return;
  p.putBytes("drive", &driveCfg, sizeof driveCfg);
  p.end();
}

// The current only counts once the user has set one (the DAC idles at the minimum).
float currentAmps() {
  const Controller::Status st = Controller::status();
  return st.currentSet ? st.amps : 0;
}

DriveModel::Limits limitsFor(const Settings &s, const DriveModel::Setup &d) {
  return DriveModel::compute(d, currentAmps(), s.leadMm, s.fullStepsPerRev);
}

bool validDrive(const DriveModel::Setup &d, String &why) {
  if (d.supplyV != 0 && !(d.supplyV >= SUPPLY_MIN_V && d.supplyV <= SUPPLY_MAX_V))
    why = strf("supply must be %.0f to %.0f V (5 V regulator TSR 1-2450E input range)",
               SUPPLY_MIN_V, SUPPLY_MAX_V);
  else if (!(d.loadKg >= 0 && d.loadKg <= DRIVE_MAX_LOAD_KG))
    why = strf("load must be 0 to %.0f kg", DRIVE_MAX_LOAD_KG);
  else if (d.vertical && d.loadKg > DRIVE_MAX_LOAD_KG / 2)
    why = strf("vertical load must be at most %.0f kg (stage rating)", DRIVE_MAX_LOAD_KG / 2);
  else
    return true;
  return false;
}

// Sets the engine's speed for the next motion. Speed and acceleration never
// exceed the drive limits while a supply voltage is set.
void applySpeed(float mmPerSec) {
  const DriveModel::Limits lim = limitsFor(cfg, driveCfg);
  float v = min(mmPerSec, speedCap());
  float a = cfg.accel;
  if (lim.known) {
    v = min(v, lim.speedMms);
    a = min(a, lim.accelMms2);
  }
  StepperEngine::setMaxSpeed(v * spm());
  StepperEngine::setAcceleration(a * spm());
}

void clearReference(const char *why) {
  if (!isHomed) return;
  isHomed = false;
  Events::post(Level::Warn, "ref", "Axis reference lost (%s); set home again", why);
}

// Everything that must hold before the motor may move.
Result ready() {
  if (isEstopped) return Result::fail("Emergency stop active; press RESET");
  const DriveModel::Limits lim = limitsFor(cfg, driveCfg);
  if (lim.known && !lim.canHold)
    return Result::fail(strf("current %.2f A is too low for the %.1f kg load; raise the current",
                             currentAmps(), driveCfg.loadKg));
  if (lim.known && lim.speedMms < 0.1f)
    return Result::fail(strf("supply %.1f V is too low to drive %.2f A", driveCfg.supplyV, currentAmps()));
  return Controller::enableOutputs();
}

Result checkWindow(int32_t target) {
  if (!limitsActive()) return Result::okay();
  if (target < 0 || target > strokeSteps())
    return Result::fail(strf("target %.3f mm is outside the travel 0 to %.1f mm", toMm(target),
                             cfg.strokeMm));
  return Result::okay();
}

Result startMoveTo(int32_t target, float mmPerSec) {
  Result r = checkWindow(target);
  if (!r.ok) return r;
  r = ready();
  if (!r.ok) return r;
  isJogging = false;
  applySpeed(mmPerSec);
  StepperEngine::moveTo(target);
  positionMode = true;
  return Result::okay(strf("moving to %.3f mm", toMm(target)));
}

bool validSettings(const Settings &s, String &why) {
  if (!(s.leadMm >= 0.5f && s.leadMm <= 50.0f)) why = "lead must be 0.5 to 50 mm";
  else if (s.fullStepsPerRev < 20 || s.fullStepsPerRev > 1000) why = "steps/rev must be 20 to 1000";
  else if (!(s.strokeMm >= 1.0f && s.strokeMm <= 2000.0f)) why = "stroke must be 1 to 2000 mm";
  else if (!(s.maxSpeed >= 0.1f && s.maxSpeed <= AXIS_MAX_LINEAR_SPEED))
    why = strf("max speed must be 0.1 to %.0f mm/s", AXIS_MAX_LINEAR_SPEED);
  else if (!(s.accel >= 1.0f && s.accel <= 5000.0f)) why = "acceleration must be 1 to 5000 mm/s2";
  else if (s.stepMode > 7) why = "step mode must be 0 to 7";
  else return true;
  return false;
}

}  // namespace

void begin() {
  load();
  String why;
  if (!validSettings(cfg, why)) {
    Events::post(Level::Warn, "cfg", "Stored axis settings invalid (%s); using defaults", why.c_str());
    cfg = {AXIS_DEFAULT_LEAD_MM,  AXIS_DEFAULT_FULL_STEPS, AXIS_DEFAULT_STROKE_MM,
           AXIS_DEFAULT_SPEED_MMS, AXIS_DEFAULT_ACCEL_MMS2, BOOT_STEP_MODE, true};
  }
  Controller::setStepMode(cfg.stepMode);
  applySpeed(cfg.maxSpeed);
}

void poll() {
  if (isJogging && int32_t(millis() - jogDeadline) > 0) {
    jogStop();
    Events::post(Level::Warn, "jog", "Jog stopped: HMI stopped refreshing (link lost?)");
  }
  if (isJogging && !StepperEngine::isRunning() && positionMode) isJogging = false;  // hit a limit

  const TB67S128::Fault f = Controller::status().fault;
  if (f != TB67S128::Fault::None && lastFault == TB67S128::Fault::None) {
    isJogging = false;
    clearReference("driver fault");
  }
  lastFault = f;

  // A new current changes the drive limits; republish them to the HMI.
  const float amps = currentAmps();
  if (amps != lastAmps) {
    lastAmps = amps;
    version++;
  }
}

const Settings &settings() { return cfg; }
uint32_t settingsVersion() { return version; }

Result applySettings(const Settings &s) { return applyAll(s, driveCfg); }

const DriveModel::Setup &drive() { return driveCfg; }
DriveModel::Limits limits() { return limitsFor(cfg, driveCfg); }

Result applyAll(const Settings &in, const DriveModel::Setup &d) {
  Settings s = in;
  String why;
  if (!validSettings(s, why)) return Result::fail(why);
  if (!validDrive(d, why)) return Result::fail(why);
  const bool kinematicsChange = s.leadMm != cfg.leadMm || s.fullStepsPerRev != cfg.fullStepsPerRev ||
                                s.stepMode != cfg.stepMode;
  if (kinematicsChange && StepperEngine::isRunning())
    return Result::fail("stop the motor before changing lead, steps/rev or step mode");

  // Keep speed and acceleration inside the drive limits.
  String lowered;
  const DriveModel::Limits lim = limitsFor(s, d);
  if (lim.known) {
    const float vmax = max(0.1f, floorf(lim.speedMms * 10) / 10);
    const float amax = max(1.0f, floorf(lim.accelMms2));
    if (s.maxSpeed > vmax) {
      s.maxSpeed = vmax;
      lowered += strf("; move speed lowered to %.1f mm/s", vmax);
    }
    if (s.accel > amax) {
      s.accel = amax;
      lowered += strf("; acceleration lowered to %.0f mm/s2", amax);
    }
  }

  const bool driveChange = memcmp(&d, &driveCfg, sizeof d) != 0;
  if (driveChange) {
    driveCfg = d;
    saveDrive();
    if (d.supplyV > 0)
      Events::post(Level::Info, "drive", "Drive supply set to %.1f V, load %.1f kg %s", d.supplyV,
                   d.loadKg, d.vertical ? "vertical" : "horizontal");
    else
      Events::post(Level::Warn, "drive", "Drive supply cleared; speed limits from the drive model are off");
  }

  const float mm = positionMm();
  cfg = s;
  if (kinematicsChange) {
    // Keep the physical position: same mm, new steps-per-mm.
    Controller::setStepMode(cfg.stepMode);
    StepperEngine::setPosition(toSteps(mm));
  }
  applySpeed(cfg.maxSpeed);
  save();
  version++;
  return Result::okay(String("settings saved") + lowered);
}

float stepsPerMm() { return spm(); }
float speedCap() { return min(AXIS_MAX_LINEAR_SPEED, ABS_MAX_SPEED / spm()); }

Result moveToMm(float mm) {
  if (!isHomed) return Result::fail("axis not homed; jog to the reference and SET HOME first");
  return startMoveTo(toSteps(mm), cfg.maxSpeed);
}

Result moveByMm(float mm) { return moveBySteps(toSteps(mm)); }

Result moveToSteps(int32_t steps) {
  if (!isHomed) return Result::fail("axis not homed; set home first");
  return startMoveTo(steps, cfg.maxSpeed);
}

Result moveBySteps(int32_t steps) {
  if (!isHomed && abs(steps) > strokeSteps())
    return Result::fail(strf("not homed: relative moves are limited to %.1f mm", cfg.strokeMm));
  const int32_t base =
      (positionMode && StepperEngine::isRunning()) ? StepperEngine::target() : StepperEngine::position();
  return startMoveTo(base + steps, cfg.maxSpeed);
}

Result runSteps(float sps) {
  if (sps == 0) {
    stop();
    return Result::okay("stopping");
  }
  const float mms = fabsf(sps) / spm();
  if (limitsActive()) return startMoveTo(sps > 0 ? strokeSteps() : 0, mms);
  Result r = ready();
  if (!r.ok) return r;
  isJogging = false;
  applySpeed(mms);
  StepperEngine::run(sps > 0 ? INFINITY : -INFINITY);  // engine clamps to its max speed
  positionMode = false;
  return Result::okay(strf("running at %.2f mm/s", sps > 0 ? mms : -mms));
}

Result jog(int8_t dir, float mms) {
  if (dir == 0) {
    jogStop();
    return Result::okay("jog stopped");
  }
  if (!(mms > 0)) return Result::fail("jog speed must be > 0");
  const bool refresh = isJogging && StepperEngine::isRunning();
  Result r;
  if (limitsActive()) {
    const int32_t end = dir > 0 ? strokeSteps() : 0;
    if (StepperEngine::position() == end) return Result::fail("at end of travel");
    r = startMoveTo(end, mms);
  } else {
    r = ready();
    if (r.ok) {
      applySpeed(mms);
      StepperEngine::run(dir > 0 ? INFINITY : -INFINITY);
      positionMode = false;
    }
  }
  if (!r.ok) return r;
  isJogging = true;
  jogDeadline = millis() + JOG_TIMEOUT_MS;
  return Result::okay(refresh ? "jog" : strf("jogging %s at %.2f mm/s", dir > 0 ? "positive" : "negative", mms));
}

void jogStop() {
  if (!isJogging) return;
  isJogging = false;
  StepperEngine::stop();
  positionMode = false;
}

void stop() {
  isJogging = false;
  StepperEngine::stop();
  positionMode = false;
}

void estop() {
  const bool wasMoving = StepperEngine::isRunning();
  StepperEngine::emergencyStop();
  isJogging = false;
  positionMode = false;
  if (wasMoving) clearReference("emergency stop while moving");
  if (!isEstopped) {
    isEstopped = true;
    Events::post(Level::Alarm, "estop", "EMERGENCY STOP: motion stopped and locked until RESET");
  }
}

Result reset() {
  const bool hadFault = Controller::status().fault != TB67S128::Fault::None;
  if (hadFault) Controller::clearFault();
  const bool hadEstop = isEstopped;
  isEstopped = false;
  if (hadFault || hadEstop) {
    Events::post(Level::Info, "reset", "Reset: %s%s%s", hadEstop ? "emergency stop released" : "",
                 hadEstop && hadFault ? ", " : "", hadFault ? "driver fault cleared" : "");
    return Result::okay("reset done");
  }
  return Result::okay("nothing to reset");
}

bool estopped() { return isEstopped; }

Result setHome() {
  if (StepperEngine::isRunning()) return Result::fail("stop the motor before setting home");
  StepperEngine::setPosition(0);
  isHomed = true;
  Events::post(Level::Info, "home", "Home set: current position is 0.000 mm");
  return Result::okay("home set");
}

bool homed() { return isHomed; }

Result setStepMode(uint8_t mode) {
  Settings s = cfg;
  s.stepMode = mode;
  return applySettings(s);
}

Result setMaxSpeedSteps(float sps) {
  Settings s = cfg;
  s.maxSpeed = sps / spm();
  return applySettings(s);
}

Result setAccelSteps(float sps2) {
  Settings s = cfg;
  s.accel = sps2 / spm();
  return applySettings(s);
}

float positionMm() { return toMm(StepperEngine::position()); }
float targetMm() { return toMm(StepperEngine::target()); }
float speedMms() { return StepperEngine::speed() / spm(); }
bool jogging() { return isJogging; }

}  // namespace Axis
