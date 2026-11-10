#include "drive_tb6612.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_rom_gpio.h>
#include <math.h>
#include <soc/gpio_sig_map.h>

#include "board_pins.h"
#include "rover_config.h"

namespace {

using rover_pins::CH_IN1;
using rover_pins::CH_IN2;
using rover_pins::N_CH;

constexpr uint32_t PWM_MAX = (1u << DRIVE_PWM_BITS) - 1;
constexpr ledc_mode_t MODE = LEDC_LOW_SPEED_MODE;  // the only LEDC mode on the S3

enum Dir : int8_t { BRAKE = 0, FWD = 1, REV = -1 };
int8_t g_dir[N_CH];
bool g_active = false;
bool g_ok = false;

// Drive a pin as a plain GPIO (detached from the LEDC signal).
void plain(int pin, int level) {
  gpio_set_level((gpio_num_t)pin, level);
  esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
}

void set_dir(int ch, int8_t d) {
  if (g_dir[ch] == d) return;
  const ledc_channel_t lc = (ledc_channel_t)ch;
  ledc_set_duty(MODE, lc, 0);
  ledc_update_duty(MODE, lc);
  if (d == FWD) {
    plain(CH_IN2[ch], 0);
    ledc_set_pin(CH_IN1[ch], MODE, lc);
  } else if (d == REV) {
    plain(CH_IN1[ch], 0);
    ledc_set_pin(CH_IN2[ch], MODE, lc);
  } else {
    plain(CH_IN1[ch], 1);
    plain(CH_IN2[ch], 1);
  }
  g_dir[ch] = d;
}

void write(int ch, float duty) {
  const float a = fminf(fabsf(duty), 1.0f);
  const uint32_t d = (uint32_t)(a * PWM_MAX + 0.5f);
  if (d == 0) {
    set_dir(ch, BRAKE);
    return;
  }
  set_dir(ch, duty > 0 ? FWD : REV);
  ledc_set_duty(MODE, (ledc_channel_t)ch, d);
  ledc_update_duty(MODE, (ledc_channel_t)ch);
}

}  // namespace

namespace drive {

bool begin() {
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  ledc_timer_config_t t = {};
  t.speed_mode = MODE;
  t.duty_resolution = (ledc_timer_bit_t)DRIVE_PWM_BITS;
  t.timer_num = LEDC_TIMER_0;
  t.freq_hz = DRIVE_PWM_HZ;
  t.clk_cfg = LEDC_AUTO_CLK;
  bool ok = ledc_timer_config(&t) == ESP_OK;
  for (int ch = 0; ch < N_CH; ++ch) {
    for (int p : {CH_IN1[ch], CH_IN2[ch]}) {
      gpio_reset_pin((gpio_num_t)p);
      gpio_set_direction((gpio_num_t)p, GPIO_MODE_OUTPUT);
      gpio_set_level((gpio_num_t)p, 0);
    }
    ledc_channel_config_t c = {};
    c.gpio_num = CH_IN1[ch];
    c.speed_mode = MODE;
    c.channel = (ledc_channel_t)ch;
    c.timer_sel = LEDC_TIMER_0;
    c.duty = 0;
    c.hpoint = 0;
    ok &= ledc_channel_config(&c) == ESP_OK;
    g_dir[ch] = FWD;  // LEDC is on IN1 now
    set_dir(ch, BRAKE);
  }
  g_ok = ok;
  return ok;
}

void standby(bool on) {
  if (!g_ok) on = false;
  digitalWrite(PIN_STBY, on ? HIGH : LOW);
  g_active = on;
}

bool active() { return g_active; }

void set_sides(float dl, float dr) {
  for (int ch = 0; ch < N_CH; ++ch) {
    float d = rover_pins::CH_LEFT[ch] ? dl : dr;
    if (ROVER_CH_INVERT & (1u << ch)) d = -d;
    write(ch, d);
  }
}

void set_channels(const float duty[8]) {
  for (int ch = 0; ch < N_CH; ++ch) {
    float d = duty[ch];
    if (ROVER_CH_INVERT & (1u << ch)) d = -d;
    write(ch, d);
  }
}

void brake_all() {
  for (int ch = 0; ch < N_CH; ++ch) write(ch, 0.0f);
}

void hard_off() {
  digitalWrite(PIN_STBY, LOW);
  g_active = false;
}

}  // namespace drive
