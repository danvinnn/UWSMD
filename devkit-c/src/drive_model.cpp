#include "drive_model.h"

#include "config.h"

namespace DriveModel {

Limits compute(const Setup &s, float amps, float leadMm, uint16_t fullStepsPerRev) {
  Limits r = {false, 0, 0, 0, 0, 0, false};
  if (!(s.supplyV > 0) || !(amps > 0) || !(leadMm > 0)) return r;
  r.known = true;

  const float leadM = leadMm / 1000.0f;
  const float mmPerRad = leadMm / TWO_PI;

  // Corner speed: positive root of a w^2 + b w + c = 0.
  const float ke = MOTOR_HOLD_NM / (sqrtf(2.0f) * MOTOR_RATED_AMPS);
  const float poles = fullStepsPerRev / 4.0f;
  const float x = poles * MOTOR_HENRY * amps;
  const float ir = amps * MOTOR_OHMS;
  const float a = ke * ke + x * x;
  const float b = 2.0f * ir * ke;
  const float c = ir * ir - s.supplyV * s.supplyV;
  const float w = c >= 0 ? 0 : (-b + sqrtf(b * b - 4.0f * a * c)) / (2.0f * a);
  r.cornerMms = w * mmPerRad;
  r.speedMms = min(r.cornerMms * DRIVE_SPEED_MARGIN, AXIS_MAX_LINEAR_SPEED);

  // Torque and acceleration.
  const float g = 9.81f;
  r.torqueNm = MOTOR_HOLD_NM * (amps / MOTOR_RATED_AMPS) * DRIVE_TORQUE_MARGIN;
  const float force = s.loadKg * g * (s.vertical ? 1.0f : RAIL_FRICTION);
  r.loadNm = force * leadM / (TWO_PI * SCREW_EFFICIENCY);
  r.canHold = r.torqueNm > r.loadNm;
  const float k = leadM / TWO_PI;  // m of travel per rad
  const float inertia = MOTOR_ROTOR_KGM2 + SCREW_KGM2 + s.loadKg * k * k / SCREW_EFFICIENCY;
  const float alpha = r.canHold ? (r.torqueNm - r.loadNm) / inertia : 0;  // rad/s2
  r.accelMms2 = min(alpha * mmPerRad, DRIVE_ACCEL_CAP);
  return r;
}

}  // namespace DriveModel
