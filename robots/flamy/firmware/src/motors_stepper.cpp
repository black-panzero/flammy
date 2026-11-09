// STEP/DIR stepper backend (A4988 / DRV8825 / MP6500 / TMC2208 standalone)
// on FastAccelStepper 2.0.1 (hardware step generation: MCPWM/PCNT or RMT,
// chosen by the library per target).
//
// The controller integrates a_cmd into the wheel speed itself (deterministic,
// shared with the simulator); here we only make each motor track that speed:
// setSpeedInMilliHz(|v|) + runForward()/runBackward() with a high ramp
// acceleration, which is what moveByAcceleration() does internally but lets
// the left/right yaw split command each wheel independently.
#include "flamy_config.h"

#if defined(FLAMY_MOTOR_STEPPER)

#include <Arduino.h>
#include <FastAccelStepper.h>
#include <math.h>

#include <initializer_list>

#include "motor_math.h"
#include "motors.h"

namespace {

FastAccelStepperEngine g_engine;

// A4988/DRV8825 ~EN: LOW = outputs enabled.
constexpr uint8_t EN_ACTIVE = LOW;
constexpr uint8_t EN_INACTIVE = HIGH;

class StepperMotors : public Motors {
 public:
  bool begin() override {
    pinMode(PIN_EN, OUTPUT);
    digitalWrite(PIN_EN, EN_INACTIVE);
#if defined(SUPPORT_CPU_AFFINITY)
    // FastAccelStepper's ramp task on core 0 with comms; core 1 is reserved
    // for the 200 Hz control loop. Single-core targets ignore the hint.
    g_engine.init(portNUM_PROCESSORS > 1 ? 0 : 255);
#else
    g_engine.init();
#endif
#if defined(CONFIG_IDF_TARGET_ESP32) && defined(SUPPORT_SELECT_DRIVER_TYPE)
    // Classic ESP32: pin both steppers to RMT. scripts/fas_iram_trim.py moves the
    // (never-used) I2S driver out of IRAM, so it must never be selected as a fallback.
    left_ = g_engine.stepperConnectToPin(PIN_STEP_L, DRIVER_RMT);
    right_ = g_engine.stepperConnectToPin(PIN_STEP_R, DRIVER_RMT);
#else
    left_ = g_engine.stepperConnectToPin(PIN_STEP_L);
    right_ = g_engine.stepperConnectToPin(PIN_STEP_R);
#endif
    if (!left_ || !right_) return false;
    for (FastAccelStepper* s : {left_, right_}) {
      // EN is driven manually (one shared pin for both drivers); no auto-enable.
      s->setAutoEnable(false);
      s->setAcceleration(STEPPER_TRACK_ACCEL_STEPS_S2);
      s->setSpeedInHz(1000);
    }
    left_->setDirectionPin(PIN_DIR_L);
    right_->setDirectionPin(PIN_DIR_R);
    return true;
  }

  void enable(bool on) override {
    if (on == enabled_) return;
    if (!on) {
      if (left_) left_->forceStop();
      if (right_) right_->forceStop();
      last_l_ = last_r_ = 0;
    }
    digitalWrite(PIN_EN, on ? EN_ACTIVE : EN_INACTIVE);
    enabled_ = on;
  }
  bool enabled() const override { return enabled_; }

  void set_wheels(const MotorConfig& c, float v_left, float v_right, float a_cmd,
                  float dt) override {
    (void)a_cmd;
    (void)dt;
    if (!enabled_) return;
    drive(left_, c, c.invert_left ? -v_left : v_left, &last_l_);
    drive(right_, c, c.invert_right ? -v_right : v_right, &last_r_);
  }

  void get_speeds(const MotorConfig& c, float* v_left, float* v_right) override {
    *v_left = speed_mm_s(left_, c) * (c.invert_left ? -1.0f : 1.0f);
    *v_right = speed_mm_s(right_, c) * (c.invert_right ? -1.0f : 1.0f);
  }

  void get_distances(const MotorConfig& c, float* d_left, float* d_right) override {
    const float pl = left_ ? (float)left_->getCurrentPosition() : 0.0f;
    const float pr = right_ ? (float)right_->getCurrentPosition() : 0.0f;
    *d_left = motor_math::steps_to_mm(pl, c.wheel_diameter_mm, c.steps_per_rev) *
              (c.invert_left ? -1.0f : 1.0f);
    *d_right = motor_math::steps_to_mm(pr, c.wheel_diameter_mm, c.steps_per_rev) *
               (c.invert_right ? -1.0f : 1.0f);
  }

  bool has_encoders() const override { return false; }

 private:
  static float speed_mm_s(FastAccelStepper* s, const MotorConfig& c) {
    if (!s) return 0.0f;
    // realtime=false: ramp-generator speed, smooth (sign = direction).
    const float hz = s->getCurrentSpeedInMilliHz(false) * 0.001f;
    const float circ = motor_math::PI_F * c.wheel_diameter_mm;
    return c.steps_per_rev > 0 ? hz / c.steps_per_rev * circ : 0.0f;
  }

  static void drive(FastAccelStepper* s, const MotorConfig& c, float v_mm_s, float* last) {
    if (!s) return;
    float steps = motor_math::mm_s_to_steps_s(v_mm_s, c.wheel_diameter_mm, c.steps_per_rev);
    if (steps > STEPPER_MAX_SPEED_STEPS_S) steps = STEPPER_MAX_SPEED_STEPS_S;
    if (steps < -STEPPER_MAX_SPEED_STEPS_S) steps = -STEPPER_MAX_SPEED_STEPS_S;
    if (fabsf(steps) < STEPPER_MIN_SPEED_STEPS_S) {
      if (*last != 0.0f) s->stopMove();  // decelerate to standstill
      *last = 0.0f;
      return;
    }
    // Skip redundant updates (< 0.5 step/s change, same direction).
    if ((steps > 0) == (*last > 0) && fabsf(steps - *last) < 0.5f && *last != 0.0f) return;
    s->setSpeedInMilliHz((uint32_t)(fabsf(steps) * 1000.0f));
    s->setAcceleration(STEPPER_TRACK_ACCEL_STEPS_S2);
    if (steps > 0) s->runForward();
    else s->runBackward();
    *last = steps;
  }

  FastAccelStepper* left_ = nullptr;
  FastAccelStepper* right_ = nullptr;
  bool enabled_ = false;
  float last_l_ = 0, last_r_ = 0;
};

StepperMotors g_motors;

}  // namespace

Motors* motors_create() { return &g_motors; }

#endif  // FLAMY_MOTOR_STEPPER
