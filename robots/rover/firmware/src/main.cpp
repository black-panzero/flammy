// Rover firmware entry point (ESP32-S3-DevKitC-1 N16R8, env rover_esp32s3).
//   core 1: control_task (200 Hz): IMU, supervisor, skid steer, 8 TB6612 channels
//   core 0: comms::task  (firmware/common links): BLE / UDP / serial, params, telemetry
#include <Arduino.h>
#include <esp_system.h>
#include <math.h>

#include "board_pins.h"
#include "comms.h"
#include "drive_tb6612.h"
#include "fwp1.h"
#include "params_nvs.h"
#include "rover_config.h"
#include "rover_params.h"
#include "shared.h"

using namespace fwp1;

// ------------------------------------------------------------ shared state
params_core::Store g_params(rover_params::TABLE, rover_params::COUNT);
rover::Supervisor g_sup;
portMUX_TYPE g_sup_mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool g_motor_ok = true;
volatile bool g_calib_save_pending = false;

static Telemetry g_telem = {};
static portMUX_TYPE g_telem_mux = portMUX_INITIALIZER_UNLOCKED;

void telemetry_publish(const Telemetry& t) {
  portENTER_CRITICAL(&g_telem_mux);
  g_telem = t;
  portEXIT_CRITICAL(&g_telem_mux);
}

Telemetry telemetry_read() {
  portENTER_CRITICAL(&g_telem_mux);
  Telemetry t = g_telem;
  portEXIT_CRITICAL(&g_telem_mux);
  return t;
}

// ------------------------------------------------------------ comms hooks
namespace {

class RoverRobot : public comms::Robot {
 public:
  safety_core::RxResult on_frame(uint32_t now, const Frame& f) override {
    SupLock l;
    return g_sup.on_frame(now, f.src, f.type, f.payload, f.len);
  }
  bool nvs_write_allowed() override {
    SupLock l;
    return !g_sup.motors_enabled();
  }
  uint8_t info_motor() override { return MOTOR_DC_MULTI; }
  uint8_t info_caps() override { return 0; }  // no encoders
  float telem_hz() override { return TELEM_HZ; }
  float vbat_scale() override { return ROVER_VBAT_SCALE; }
  void led_state(uint8_t* st, uint8_t* faults) override {
    const Telemetry t = telemetry_read();
    *st = t.state;
    *faults = t.faults;
  }
  uint32_t last_event(const char** text) override {
    SupLock l;
    *text = g_sup.last_event();  // string literal: safe after unlock
    return g_sup.event_counter();
  }

  void send_telemetry(uint32_t now) override {
    const Telemetry t = telemetry_read();
    State s;
    s.t_ms = t.t_ms;
    s.pitch_deg = t.pitch_deg;
    s.pitch_rate_dps = t.pitch_rate_dps;
    s.yaw_rate_dps = t.yaw_rate_dps;
    s.v_left = t.v_left;
    s.v_right = t.v_right;
    s.x_mm = t.x_mm;
    s.y_mm = t.y_mm;
    s.heading_deg = t.heading_deg;
    s.vbat_mv = t.vbat_mv;
    s.state = t.state;
    s.faults = t.faults;
    s.owner = t.owner;
    s.cmd_v = t.cmd_v;
    s.cmd_w = t.cmd_w;
    s.loop_us = t.loop_us;
    uint8_t p[STATE_LEN];
    build_state(p, s);
    comms::broadcast(T_STATE, p, STATE_LEN, now);

    Imu m;
    m.t_ms = t.t_ms;
    m.ax = t.ax; m.ay = t.ay; m.az = t.az;
    m.gx = t.gx; m.gy = t.gy; m.gz = t.gz;
    m.pitch = t.pitch_deg;
    m.roll = t.roll_deg;
    m.accel_trust = t.accel_trust;
    uint8_t q[IMU_LEN];
    build_imu(q, m);
    comms::broadcast(T_IMU, q, IMU_LEN, now);

    Actuators a;  // rover: side duties + the running setup skill (no thrust model, no stand)
    a.t_ms = t.t_ms;
    a.duty_l = t.duty_l;
    a.duty_r = t.duty_r;
    a.skill_id = t.skill_id;
    a.skill_t_ms = t.skill_ms > 65535 ? 65535 : (uint16_t)t.skill_ms;
    uint8_t r[ACTUATORS_LEN];
    build_actuators(r, a);
    comms::broadcast(T_ACTUATORS, r, ACTUATORS_LEN, now);
    // JOINTS: not sent, the hardware has no bogie encoders.
  }

  void loop(uint32_t now) override {
    stall_watchdog(now);
    if (g_calib_save_pending) {
      // Only reached in CALIBRATING -> IDLE (motors off), so a flash write is safe.
      const bool ok = control_save_bias();
      g_calib_save_pending = false;
      wd_last_change_ = millis();
      log_post(ok ? LOG_INFO : LOG_ERROR, ok ? "gyro bias saved to NVS" : "gyro bias save failed");
    }
  }

 private:
  // Cut STBY in hardware if the control loop stops ticking while driving.
  void stall_watchdog(uint32_t now) {
    const Telemetry t = telemetry_read();
    const bool moving = t.state == ST_ACTIVE || t.state == ST_WHEELS_TEST;
    if (t.tick != last_tick_ || !moving) {
      last_tick_ = t.tick;
      wd_last_change_ = now;
      tripped_ = false;
      return;
    }
    if (!tripped_ && (int32_t)(now - wd_last_change_) > CONTROL_STALL_MS) {
      tripped_ = true;
      drive::hard_off();
      g_motor_ok = false;
      log_post(LOG_ERROR, "control loop stalled > %d ms: drivers in standby", CONTROL_STALL_MS);
    }
  }
  uint32_t last_tick_ = 0, wd_last_change_ = 0;
  bool tripped_ = false;
};

RoverRobot g_robot;

}  // namespace

// ------------------------------------------------------------ setup
void setup() {
  pinMode(PIN_STBY, OUTPUT);  // drivers off before anything else
  digitalWrite(PIN_STBY, LOW);

  comms::Config cc;
  cc.name_prefix = ROVER_NAME_PREFIX;
  cc.fw_version = ROVER_FW_VERSION;
  cc.link.nvs_prefix = ROVER_NVS_PREFIX;
  cc.link.ap_password = ROVER_SOFTAP_PASSWORD;
  cc.link.mdns_host = ROVER_MDNS_HOST;
  cc.link.mdns_service = ROVER_MDNS_HOST;
  cc.link.udp_port = ROVER_UDP_PORT;
  cc.link.serial_baud = SERIAL_BAUD;
  cc.pin_vbat = PIN_VBAT;
  cc.pin_led = PIN_LED;
  cc.led_rgb = ROVER_LED_IS_RGB;
  cc.params = &g_params;
  cc.robot = &g_robot;
  comms::begin(cc);  // serial + log queue first, so boot messages are kept

  uint8_t boot_faults = 0;
  const esp_reset_reason_t rr = esp_reset_reason();
  if (rr == ESP_RST_BROWNOUT) boot_faults |= F_BROWNOUT;

  const int loaded = params_nvs::load(ROVER_NVS_PREFIX, g_params);
  log_post(LOG_INFO, "%s fw %s board %s, 8 TB6612 channels, %d stored params", comms::device_name(),
           ROVER_FW_VERSION, PX_BOARD_NAME, loaded);
  if (!g_params.valid()) log_post(LOG_ERROR, "rover param table is malformed");
  if (rr == ESP_RST_BROWNOUT) log_post(LOG_WARN, "reset by BROWNOUT: check battery/wiring");
  if (rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_PANIC)
    log_post(LOG_WARN, "previous reset: watchdog/panic (reason %d)", (int)rr);

  boot_faults |= control_begin();
  {
    SupLock l;
    g_sup.begin(millis(), boot_faults);
  }
  xTaskCreatePinnedToCore(control_task, "control", 6144, nullptr, 20, nullptr, 1);
  xTaskCreatePinnedToCore(comms::task, "comms", 8192, nullptr, 5, nullptr, 0);
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }
