#pragma once

#include <Arduino.h>

// ---------------------------------------------------------------------------
// Pin map (ESP32-DevKitC)
// ---------------------------------------------------------------------------
constexpr uint8_t PIN_NSTBY  = 33;  // TB67S128 STBY: LOW = standby, HIGH = active
constexpr uint8_t PIN_STEP   = 25;  // TB67S128 STEP (CLK), one microstep per rising edge
constexpr uint8_t PIN_DIR    = 26;  // TB67S128 DIR (CW/CCW)
constexpr uint8_t PIN_ENABLE = 27;  // TB67S128 EN: HIGH = outputs enabled
constexpr uint8_t PIN_MODE0  = 16;
constexpr uint8_t PIN_MODE1  = 17;
constexpr uint8_t PIN_MODE2  = 18;
// Open-drain error flags, pulled up to IOREF (3.3 V) on the carrier. IO34/IO35
// are input-only with no internal pull-ups, so the carrier pull-ups are required.
constexpr uint8_t PIN_LO0    = 34;
constexpr uint8_t PIN_LO1    = 35;
constexpr uint8_t PIN_SDA    = 21;  // MCP4725 SDA
constexpr uint8_t PIN_SCL    = 22;  // MCP4725 SCL
constexpr uint8_t PIN_LED1   = 23;  // status
constexpr uint8_t PIN_LED2   = 19;  // motion
constexpr uint8_t PIN_LED3   = 5;   // fault (IO5 is a strapping pin; may flicker at reset)

// ---------------------------------------------------------------------------
// MCP4725 (drives the TB67S128 VREF pin)
// ---------------------------------------------------------------------------
constexpr uint32_t I2C_FREQ_HZ = 400000;
constexpr float DAC_VDD_VOLTS  = 3.30f;  // DAC supply = full-scale output voltage
// Addresses 0x60..0x67 are scanned at boot; this is only the preferred one.
constexpr uint8_t DAC_DEFAULT_ADDR = 0x60;
// The DAC and the ESP32 run from separate 3.3 V supplies, so at power up the
// DAC can be left holding SDA low. The firmware clocks the bus free before each
// search, and keeps searching at this interval while the DAC is missing.
constexpr uint32_t DAC_RETRY_MS = 2000;

// ---------------------------------------------------------------------------
// TB67S128FTG current limit (Pololu carrier, GAIN_SEL low/default):
//   I_limit [A] = VREF [V] * 1.56     (use 0.78 if GAIN_SEL is tied high)
// The trimmer is removed, so the MCP4725 is the only VREF source.
//   0.5 A -> VREF 0.321 V (DAC code ~398),  2.0 A -> VREF 1.282 V (code ~1591)
//   Resolution: ~1.26 mA per DAC code at 3.3 V full scale.
// ---------------------------------------------------------------------------
constexpr float CURRENT_PER_VREF  = 1.56f;
constexpr float MIN_CURRENT_AMPS  = 0.5f;  // supported motor range (9-24 V motors)
constexpr float MAX_CURRENT_AMPS  = 2.0f;

// ---------------------------------------------------------------------------
// TB67S128FTG timing and fault detection
// ---------------------------------------------------------------------------
constexpr uint32_t STBY_WAKE_MS      = 5;  // settle time after leaving standby
constexpr uint32_t STBY_CLEAR_MS     = 1;  // standby pulse used to clear a latched fault
// LO0/LO1 must hold the same non-normal state this long before a fault is
// latched. Filters noise and the moment where one flag has fallen before the other.
constexpr uint32_t FAULT_DEBOUNCE_MS = 3;

// ---------------------------------------------------------------------------
// Status LEDs (GPIO -> resistor -> LED -> GND)
// ---------------------------------------------------------------------------
constexpr bool LED_ACTIVE_HIGH = true;

// ---------------------------------------------------------------------------
// Motion defaults (units are microsteps at the selected step mode)
// Step resolution (MODE2 MODE1 MODE0):
//   0 = 000 full   1 = 001 1/2    2 = 010 1/4    3 = 011 1/8
//   4 = 100 1/16   5 = 101 1/32   6 = 110 1/64   7 = 111 1/128
// ---------------------------------------------------------------------------
constexpr uint8_t BOOT_STEP_MODE     = 4;
constexpr float   DEFAULT_MAX_SPEED  = 3200.0f;  // steps/s
constexpr float   DEFAULT_ACCEL      = 8000.0f;  // steps/s^2
constexpr float   ABS_MAX_SPEED      = 40000.0f; // step ISR limit

// ---------------------------------------------------------------------------
// Linear axis defaults (100 mm SFU1605 ball-screw stage). All of these are
// editable from the HMI and stored in NVS; these apply on first boot only.
// ---------------------------------------------------------------------------
constexpr float    AXIS_DEFAULT_LEAD_MM    = 5.0f;    // mm per screw revolution
constexpr uint16_t AXIS_DEFAULT_FULL_STEPS = 200;     // 1.8 deg motor
constexpr float    AXIS_DEFAULT_STROKE_MM  = 100.0f;
constexpr float    AXIS_DEFAULT_SPEED_MMS  = 25.0f;
constexpr float    AXIS_DEFAULT_ACCEL_MMS2 = 200.0f;
constexpr float    AXIS_MAX_LINEAR_SPEED   = 100.0f;  // stage rating, mm/s
constexpr uint32_t JOG_TIMEOUT_MS          = 400;     // jog dead-man: HMI refreshes every 150 ms

// ---------------------------------------------------------------------------
// Drive model: speed and acceleration limits from the motor supply voltage.
// The ESP32 cannot measure the supply, so the user enters it (HMI Settings)
// and confirms it. See src/drive_model.h for the method.
// ---------------------------------------------------------------------------
// Stage motor (NEMA 17, 42 x 47 mm), from its listing.
constexpr float MOTOR_RATED_AMPS   = 1.5f;     // per phase
constexpr float MOTOR_OHMS         = 0.8f;     // per phase
constexpr float MOTOR_HENRY        = 2.4e-3f;  // per phase
constexpr float MOTOR_HOLD_NM      = 1.2f;     // holding torque at rated current
constexpr float MOTOR_ROTOR_KGM2   = 87.3e-7f; // 87.3 g cm2
// SFU1605 screw, 16 mm diameter, about 260 mm long: J = pi/32 * rho * L * d^4.
constexpr float SCREW_KGM2         = 1.31e-5f;
constexpr float SCREW_EFFICIENCY   = 0.90f;    // ball screw
constexpr float RAIL_FRICTION      = 0.01f;    // linear guide rails
// Margins: the recommended speed is this share of the estimated speed where
// coil current stops reaching the limit (where OPEN LOAD trips), and only this
// share of the rated torque is counted on for acceleration.
constexpr float DRIVE_SPEED_MARGIN  = 0.80f;
constexpr float DRIVE_TORQUE_MARGIN = 0.50f;
constexpr float DRIVE_ACCEL_CAP     = 2000.0f; // mm/s2, practical ceiling for the stage
constexpr float DRIVE_MAX_LOAD_KG   = 30.0f;   // stage rating, horizontal
// Supply range accepted: the TSR 1-2450E 5 V regulator takes 7 to 36 V (the
// TB67S128 driver allows 6.5 to 44 V). Above the warning level a decelerating
// load can push the bus past the regulator limit.
constexpr float SUPPLY_MIN_V       = 7.0f;
constexpr float SUPPLY_MAX_V       = 36.0f;
constexpr float SUPPLY_WARN_V      = 30.0f;

// ---------------------------------------------------------------------------
// Network / HMI link
// ---------------------------------------------------------------------------
#define FW_VERSION "1.1.0"
constexpr uint16_t HMI_WS_PORT            = 81;
constexpr uint32_t HMI_STATE_PERIOD_MS    = 100;     // state broadcast rate
constexpr uint8_t  HMI_AUTH_MAX_FAILS     = 5;       // then lock pairing ...
constexpr uint32_t HMI_AUTH_LOCKOUT_MS    = 30000;   // ... for this long
constexpr uint8_t  PIN_BOOT_BUTTON        = 0;       // DevKitC BOOT button
constexpr uint32_t WIFI_SETUP_HOLD_MS     = 5000;    // hold BOOT to open the setup portal
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000;  // at boot, before opening the portal
constexpr uint32_t WIFI_LOST_PORTAL_MS    = 60000;   // link lost this long -> open the portal
constexpr uint16_t WIFI_PORTAL_TIMEOUT_S  = 180;     // portal closes, then retries the network
