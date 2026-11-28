#include "stepper_engine.h"

#include <driver/timer.h>
#include <soc/gpio_struct.h>

#include "config.h"

namespace StepperEngine {
namespace {

constexpr timer_group_t TIMER_GROUP = TIMER_GROUP_1;
constexpr timer_idx_t TIMER_IDX = TIMER_0;
constexpr uint32_t TIMER_DIVIDER = 8;                    // 80 MHz APB / 8
constexpr float TICKS_PER_SEC = 80e6f / TIMER_DIVIDER;   // 10 MHz -> 0.1 us
constexpr uint64_t MIN_ALARM_LEAD = 20;                  // 2 us, guards against a missed alarm
constexpr uint32_t PLANNER_PERIOD_MS = 1;
constexpr float DT = PLANNER_PERIOD_MS / 1000.0f;

enum class Mode : uint8_t { Position, Velocity };

uint8_t stepPin, dirPin;
uint32_t stepMask;  // STEP pin is < 32, so it lives in GPIO.out

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// Shared with the ISR.
volatile bool running = false;
volatile bool stepHigh = false;
volatile int32_t pos = 0;
volatile int32_t targetPos = 0;
volatile int8_t dir = 1;
volatile bool positionMode = true;
volatile uint32_t halfPeriodTicks = 0;
uint64_t nextAlarm = 0;

// Planner state (written by API calls under `mux`, read by the planner task).
Mode mode = Mode::Velocity;
float runSpeed = 0;
float vmax = DEFAULT_MAX_SPEED;
float accel = DEFAULT_ACCEL;
volatile float curSpeed = 0;  // magnitude

bool IRAM_ATTR onTimer(void *) {
  if (!running) {
    GPIO.out_w1tc = stepMask;
    stepHigh = false;
    return false;  // alarm value unchanged -> driver leaves the alarm disabled
  }
  if (stepHigh) {
    GPIO.out_w1tc = stepMask;
    stepHigh = false;
  } else {
    if (positionMode && pos == targetPos) {
      running = false;
      return false;
    }
    GPIO.out_w1ts = stepMask;
    stepHigh = true;
    pos = pos + dir;
  }
  nextAlarm += halfPeriodTicks;
  uint64_t now = timer_group_get_counter_value_in_isr(TIMER_GROUP, TIMER_IDX);
  if (nextAlarm < now + MIN_ALARM_LEAD) nextAlarm = now + MIN_ALARM_LEAD;
  timer_group_set_alarm_value_in_isr(TIMER_GROUP, TIMER_IDX, nextAlarm);
  return false;
}

uint32_t halfPeriodFor(float v) { return uint32_t(TICKS_PER_SEC / (2.0f * v)); }

// Lowest speed while moving: roughly the speed after one step from rest, so the
// first pulse is not absurdly long and the ramp gets picked up promptly.
float minSpeed(float a) { return max(sqrtf(2.0f * a), 1.0f); }

void startPulses(int8_t newDir, float v) {
  digitalWrite(dirPin, newDir > 0 ? HIGH : LOW);
  delayMicroseconds(5);  // DIR setup time before the first STEP edge
  uint64_t now;
  timer_get_counter_value(TIMER_GROUP, TIMER_IDX, &now);
  portENTER_CRITICAL(&mux);
  GPIO.out_w1tc = stepMask;
  stepHigh = false;
  dir = newDir;
  halfPeriodTicks = halfPeriodFor(v);
  nextAlarm = now + MIN_ALARM_LEAD;
  running = true;
  portEXIT_CRITICAL(&mux);
  timer_set_alarm_value(TIMER_GROUP, TIMER_IDX, nextAlarm);
  timer_set_alarm(TIMER_GROUP, TIMER_IDX, TIMER_ALARM_EN);
}

void plannerTask(void *) {
  TickType_t last = xTaskGetTickCount();
  float v = 0;
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(PLANNER_PERIOD_MS));

    portENTER_CRITICAL(&mux);
    Mode m = mode;
    float rs = runSpeed, vm = vmax, a = accel;
    int32_t p = pos, t = targetPos;
    bool isRun = running;
    int8_t d = dir;
    portEXIT_CRITICAL(&mux);

    if (!isRun) v = 0;
    const float vmin = min(minSpeed(a), vm);

    // Decide direction we want and the speed to ramp toward.
    int8_t wantDir = d;
    float vTarget = 0;
    bool wantMotion = false;
    int32_t dist = 0;
    if (m == Mode::Position) {
      dist = t - p;
      if (dist != 0) {
        wantMotion = true;
        wantDir = dist > 0 ? 1 : -1;
        vTarget = vm;
        float stopDist = v * v / (2.0f * a) + v * DT;
        if (isRun && wantDir == d && stopDist >= float(abs(dist))) vTarget = 0;
      }
    } else if (rs != 0) {
      wantMotion = true;
      wantDir = rs > 0 ? 1 : -1;
      vTarget = min(fabsf(rs), vm);
    }
    if (isRun && wantDir != d) vTarget = 0;  // must slow down before reversing

    if (isRun) {
      if (v < vTarget) v = min(v + a * DT, vTarget);
      else v = max(v - a * DT, vTarget);

      if (v < vmin) {
        bool approachingTarget = m == Mode::Position && dist != 0 && wantDir == d;
        if (vTarget == 0 && !approachingTarget) {
          running = false;  // ISR drops STEP low on its next alarm
          v = 0;
          isRun = false;
        } else {
          v = vmin;  // crawl the last steps; the ISR stops exactly on target
        }
      }
      if (isRun) halfPeriodTicks = halfPeriodFor(v);
    }

    if (!isRun && wantMotion) {
      // Wait out any final alarm of a previous run before restarting.
      if (stepHigh) continue;
      v = vmin;
      startPulses(wantDir, v);
    }
    curSpeed = v;
  }
}

}  // namespace

void begin(uint8_t step, uint8_t dirP) {
  stepPin = step;
  dirPin = dirP;
  stepMask = 1UL << stepPin;
  pinMode(stepPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  digitalWrite(stepPin, LOW);
  digitalWrite(dirPin, HIGH);

  timer_config_t cfg = {};
  cfg.divider = TIMER_DIVIDER;
  cfg.counter_dir = TIMER_COUNT_UP;
  cfg.counter_en = TIMER_PAUSE;
  cfg.alarm_en = TIMER_ALARM_DIS;
  cfg.auto_reload = TIMER_AUTORELOAD_DIS;
  cfg.intr_type = TIMER_INTR_LEVEL;
  timer_init(TIMER_GROUP, TIMER_IDX, &cfg);
  timer_set_counter_value(TIMER_GROUP, TIMER_IDX, 0);
  timer_enable_intr(TIMER_GROUP, TIMER_IDX);
  timer_isr_callback_add(TIMER_GROUP, TIMER_IDX, onTimer, nullptr, 0);
  timer_start(TIMER_GROUP, TIMER_IDX);

  // Same core as the timer ISR (registered here, on the Arduino core), so the
  // planner's critical sections exclude the ISR.
  xTaskCreatePinnedToCore(plannerTask, "stepper", 4096, nullptr, 5, nullptr, xPortGetCoreID());
}

void setMaxSpeed(float s) {
  s = constrain(s, 1.0f, ABS_MAX_SPEED);
  portENTER_CRITICAL(&mux);
  vmax = s;
  portEXIT_CRITICAL(&mux);
}

void setAcceleration(float a) {
  a = max(a, 1.0f);
  portENTER_CRITICAL(&mux);
  accel = a;
  portEXIT_CRITICAL(&mux);
}

float maxSpeed() { return vmax; }
float acceleration() { return accel; }

void moveTo(int32_t absolute) {
  portENTER_CRITICAL(&mux);
  targetPos = absolute;
  mode = Mode::Position;
  positionMode = true;
  portEXIT_CRITICAL(&mux);
}

void move(int32_t relative) {
  portENTER_CRITICAL(&mux);
  int32_t base = positionMode ? targetPos : pos;
  targetPos = base + relative;
  mode = Mode::Position;
  positionMode = true;
  portEXIT_CRITICAL(&mux);
}

void run(float s) {
  s = constrain(s, -ABS_MAX_SPEED, ABS_MAX_SPEED);
  portENTER_CRITICAL(&mux);
  runSpeed = s;
  mode = Mode::Velocity;
  positionMode = false;
  portEXIT_CRITICAL(&mux);
}

void stop() { run(0); }

void emergencyStop() {
  portENTER_CRITICAL(&mux);
  running = false;
  runSpeed = 0;
  mode = Mode::Velocity;
  positionMode = false;
  GPIO.out_w1tc = stepMask;
  stepHigh = false;
  portEXIT_CRITICAL(&mux);
}

void setPosition(int32_t p) {
  portENTER_CRITICAL(&mux);
  if (!running) {
    pos = p;
    targetPos = p;
  }
  portEXIT_CRITICAL(&mux);
}

int32_t position() { return pos; }
int32_t target() { return targetPos; }
float speed() { return running ? curSpeed * dir : 0.0f; }
bool isRunning() { return running; }

}  // namespace StepperEngine
