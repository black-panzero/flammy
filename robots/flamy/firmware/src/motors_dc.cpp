// DC gearmotor backend: DRV8833 or TB6612FNG driven through IN1/IN2 per motor
// (LEDC PWM at 20 kHz, Arduino-ESP32 3.x API: ledcAttach / ledcWrite(pin, duty)),
// optional quadrature encoders on PCNT (ESP-IDF 5 driver/pulse_cnt.h).
//
// Drive scheme (works on both chips): forward = PWM on IN1, IN2 low;
// reverse = IN1 low, PWM on IN2 (fast decay / coast between pulses).
// TB6612: tie PWMA/PWMB high, STBY to the EN pin. DRV8833: nSLEEP to EN.
// EN is active HIGH here (unlike stepper ~EN).
#include "flamy_config.h"

#if defined(FLAMY_MOTOR_DC)

#include <Arduino.h>
#include <math.h>

#include <initializer_list>

#include "motor_math.h"
#include "motors.h"

#if DC_USE_ENCODERS
#include "driver/pulse_cnt.h"
#endif

namespace {

constexpr uint32_t PWM_MAX = (1u << DC_PWM_BITS) - 1;

#if DC_USE_ENCODERS
// Quadrature x4 decoder on one PCNT unit (pattern of the ESP-IDF
// rotary_encoder example). Counts accumulate across the ±limit with accum_count.
struct Encoder {
  pcnt_unit_handle_t unit = nullptr;
  bool begin(int a, int b) {
    if (a < 0 || b < 0) return false;
    pcnt_unit_config_t ucfg = {};
    ucfg.low_limit = -30000;
    ucfg.high_limit = 30000;
    ucfg.flags.accum_count = 1;
    if (pcnt_new_unit(&ucfg, &unit) != ESP_OK) return false;
    pcnt_glitch_filter_config_t f = {};
    f.max_glitch_ns = 1000;
    pcnt_unit_set_glitch_filter(unit, &f);
    pcnt_chan_config_t ca = {};
    ca.edge_gpio_num = a;
    ca.level_gpio_num = b;
    pcnt_channel_handle_t cha = nullptr, chb = nullptr;
    if (pcnt_new_channel(unit, &ca, &cha) != ESP_OK) return false;
    pcnt_chan_config_t cb = {};
    cb.edge_gpio_num = b;
    cb.level_gpio_num = a;
    if (pcnt_new_channel(unit, &cb, &chb) != ESP_OK) return false;
    pcnt_channel_set_edge_action(cha, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(cha, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(chb, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chb, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_unit_add_watch_point(unit, ucfg.low_limit);
    pcnt_unit_add_watch_point(unit, ucfg.high_limit);
    if (pcnt_unit_enable(unit) != ESP_OK) return false;
    pcnt_unit_clear_count(unit);
    return pcnt_unit_start(unit) == ESP_OK;
  }
  int32_t count() const {
    int c = 0;
    if (unit) pcnt_unit_get_count(unit, &c);
    return c;
  }
};
#endif

class DcMotors : public Motors {
 public:
  bool begin() override {
    pinMode(PIN_EN, OUTPUT);
    digitalWrite(PIN_EN, LOW);  // driver asleep / standby
    bool ok = true;
    for (int p : {PIN_DC_L_IN1, PIN_DC_L_IN2, PIN_DC_R_IN1, PIN_DC_R_IN2}) {
      ok &= ledcAttach(p, DC_PWM_HZ, DC_PWM_BITS);
      ledcWrite(p, 0);
    }
#if DC_USE_ENCODERS
    enc_ok_ = enc_l_.begin(PIN_ENC_LA, PIN_ENC_LB) && enc_r_.begin(PIN_ENC_RA, PIN_ENC_RB);
#endif
    return ok;
  }

  void enable(bool on) override {
    if (on == enabled_) return;
    if (!on) {
      out(PIN_DC_L_IN1, PIN_DC_L_IN2, 0.0f);
      out(PIN_DC_R_IN1, PIN_DC_R_IN2, 0.0f);
      est_l_ = est_r_ = 0;
    }
    digitalWrite(PIN_EN, on ? HIGH : LOW);
    enabled_ = on;
  }
  bool enabled() const override { return enabled_; }

  void set_wheels(const MotorConfig& c, float v_left, float v_right, float a_cmd,
                  float dt) override {
    if (!enabled_) return;
    // Encoder-less speed estimate = command (PROTOCOL: estimate from the command).
    est_l_ = v_left;
    est_r_ = v_right;
    est_d_l_ += v_left * dt;
    est_d_r_ += v_right * dt;
    float dl = motor_math::dc_duty(a_cmd, v_left, c.kp_motor_dc, c.deadband_dc, DC_V_FULL_MM_S);
    float dr = motor_math::dc_duty(a_cmd, v_right, c.kp_motor_dc, c.deadband_dc, DC_V_FULL_MM_S);
    out(PIN_DC_L_IN1, PIN_DC_L_IN2, c.invert_left ? -dl : dl);
    out(PIN_DC_R_IN1, PIN_DC_R_IN2, c.invert_right ? -dr : dr);
  }

  void get_speeds(const MotorConfig& c, float* v_left, float* v_right) override {
#if DC_USE_ENCODERS
    if (enc_ok_) {
      const uint32_t now = micros();
      float dl, dr;
      get_distances(c, &dl, &dr);
      const float dt = (now - spd_t_) * 1e-6f;
      if (dt >= 0.004f) {  // differentiate over >= 4 ms windows
        spd_l_ = 0.7f * spd_l_ + 0.3f * (dl - spd_dl_) / dt;
        spd_r_ = 0.7f * spd_r_ + 0.3f * (dr - spd_dr_) / dt;
        spd_dl_ = dl;
        spd_dr_ = dr;
        spd_t_ = now;
      }
      *v_left = spd_l_;
      *v_right = spd_r_;
      return;
    }
#endif
    (void)c;
    *v_left = est_l_;
    *v_right = est_r_;
  }

  void get_distances(const MotorConfig& c, float* d_left, float* d_right) override {
#if DC_USE_ENCODERS
    if (enc_ok_) {
      *d_left = motor_math::steps_to_mm((float)enc_l_.count(), c.wheel_diameter_mm, c.steps_per_rev) *
                (c.invert_left ? -1.0f : 1.0f);
      *d_right = motor_math::steps_to_mm((float)enc_r_.count(), c.wheel_diameter_mm, c.steps_per_rev) *
                 (c.invert_right ? -1.0f : 1.0f);
      return;
    }
#endif
    (void)c;
    *d_left = est_d_l_;
    *d_right = est_d_r_;
  }

  bool has_encoders() const override { return enc_ok_; }

 private:
  static void out(int in1, int in2, float duty) {
    const uint32_t d = (uint32_t)(fminf(fabsf(duty), 1.0f) * PWM_MAX + 0.5f);
    if (duty > 0) {
      ledcWrite(in2, 0);
      ledcWrite(in1, d);
    } else if (duty < 0) {
      ledcWrite(in1, 0);
      ledcWrite(in2, d);
    } else {
      ledcWrite(in1, 0);
      ledcWrite(in2, 0);
    }
  }

  bool enabled_ = false;
  bool enc_ok_ = false;
  float est_l_ = 0, est_r_ = 0, est_d_l_ = 0, est_d_r_ = 0;
  float spd_l_ = 0, spd_r_ = 0, spd_dl_ = 0, spd_dr_ = 0;
  uint32_t spd_t_ = 0;
#if DC_USE_ENCODERS
  Encoder enc_l_, enc_r_;
#endif
};

DcMotors g_motors;

}  // namespace

Motors* motors_create() { return &g_motors; }

#endif  // FLAMY_MOTOR_DC
