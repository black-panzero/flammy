// Crab firmware entry point (ESP32-S3-DevKitC-1 N16R8, env crab_esp32s3).
//   core 1: control_task (100 Hz): IMU, supervisor, gait + IK, STS3215 bus (SYNC WRITE 50 Hz)
//   core 0: comms::task  (firmware/common links): BLE / UDP / serial, params, telemetry
//
// The crab keeps its own supervisor (lib/crab_state, a 1:1 port of crab_sim.Supervisor: DRIVE3
// vx/vy/w, per-axis ramps, 12 deg re-stand, stand/sit requests) instead of safety_core::Core,
// whose (v, w) setpoint and ramp rules are Flamy/rover-shaped; the comms hooks are the same.
#include <Arduino.h>
#include <esp_system.h>

#include "board_pins.h"
#include "comms.h"
#include "crab_config.h"
#include "crab_params.h"
#include "fwp1.h"
#include "params_nvs.h"
#include "shared.h"

using namespace fwp1;

// ------------------------------------------------------------ shared state
params_core::Store g_params(crab_params::TABLE, crab_params::COUNT);
crab::Supervisor g_sup;
portMUX_TYPE g_sup_mux = portMUX_INITIALIZER_UNLOCKED;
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

crab::SupConfig sup_cfg() {
  crab::SupConfig c;
  c.max_speed_mm_s = g_params.get(crab_params::MAX_SPEED_MM_S);
  c.max_turn_mrad_s = g_params.get(crab_params::MAX_TURN_MRAD_S);
  c.cmd_timeout_ms = g_params.get(crab_params::CMD_TIMEOUT_MS);
  return c;
}

class CrabRobot : public comms::Robot {
 public:
  safety_core::RxResult on_frame(uint32_t now, const Frame& f) override {
    const crab::SupConfig c = sup_cfg();
    SupLock l;
    const crab::RxResult r = g_sup.on_frame(now, f.src, f.type, f.payload, f.len, c);
    return {r.ack, r.status};
  }
  // crab_sim: PARAM_SAVE / WIFI_SET are refused while walking (standing still is fine: the
  // servos hold their goals through the few ms of flash stall).
  bool nvs_write_allowed() override { return !telemetry_read().walking; }
  uint8_t info_motor() override { return MOTOR_SERVO_BUS; }
  uint8_t info_caps() override { return 0; }  // comms ORs in BLE / Wi-Fi / LED / battery
  float telem_hz() override { return TELEM_HZ; }
  float vbat_scale() override { return CRAB_VBAT_SCALE; }
  void on_param_changed(uint8_t id) override { crab_params::normalize(g_params, id); }
  void led_state(uint8_t* st, uint8_t* faults) override {
    const Telemetry t = telemetry_read();
    *st = t.state;
    *faults = t.faults;
  }
  uint32_t last_event(const char** text) override {
    SupLock l;
    *text = g_sup.last_event();  // string literal or a static buffer: safe after unlock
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

    if ((int32_t)(now - next_joints_) >= 0) {  // JOINTS <= 20 Hz, manifest order
      next_joints_ = now + 1000 / JOINTS_HZ;
      double a[crab::JOINTS];
      for (int k = 0; k < crab::JOINTS; ++k) a[k] = t.joints[k];
      uint8_t j[1 + 2 * crab::JOINTS];
      const size_t n = build_joints(j, a, crab::JOINTS);
      comms::broadcast(T_JOINTS, j, n, now);
    }
  }

  void loop(uint32_t now) override {
    stall_watchdog(now);
    if (g_calib_save_pending) {
      // Only reached in CALIBRATING -> IDLE (servos limp), so a flash write is safe.
      const bool ok = control_save_bias();
      g_calib_save_pending = false;
      wd_last_change_ = millis();
      log_post(ok ? LOG_INFO : LOG_ERROR, ok ? "gyro bias saved to NVS" : "gyro bias save failed");
    }
  }

 private:
  // The servos hold their last goal if the control loop stops: drop the torque instead.
  void stall_watchdog(uint32_t now) {
    const Telemetry t = telemetry_read();
    if (t.tick != last_tick_ || !t.torque) {
      last_tick_ = t.tick;
      wd_last_change_ = now;
      tripped_ = false;
      return;
    }
    if (!tripped_ && (int32_t)(now - wd_last_change_) > CONTROL_STALL_MS) {
      tripped_ = true;
      control_emergency_torque_off();
      log_post(LOG_ERROR, "control loop stalled > %d ms: servo torque off", CONTROL_STALL_MS);
    }
  }
  uint32_t last_tick_ = 0, wd_last_change_ = 0, next_joints_ = 0;
  bool tripped_ = false;
};

CrabRobot g_robot;

}  // namespace

// ------------------------------------------------------------ setup
void setup() {
  comms::Config cc;
  cc.name_prefix = CRAB_NAME_PREFIX;
  cc.fw_version = CRAB_FW_VERSION;
  cc.link.nvs_prefix = CRAB_NVS_PREFIX;
  cc.link.ap_password = CRAB_SOFTAP_PASSWORD;
  cc.link.mdns_host = CRAB_MDNS_HOST;
  cc.link.mdns_service = CRAB_MDNS_HOST;
  cc.link.udp_port = CRAB_UDP_PORT;
  cc.link.serial_baud = SERIAL_BAUD;
  cc.pin_vbat = PIN_VBAT;
  cc.pin_led = PIN_LED;
  cc.led_rgb = CRAB_LED_IS_RGB;
  cc.params = &g_params;
  cc.robot = &g_robot;
  comms::begin(cc);  // serial + log queue first, so boot messages are kept

  uint8_t boot_faults = 0;
  const esp_reset_reason_t rr = esp_reset_reason();
  if (rr == ESP_RST_BROWNOUT) boot_faults |= F_BROWNOUT;

  const int loaded = params_nvs::load(CRAB_NVS_PREFIX, g_params);
  for (uint8_t i = 0; i < g_params.count(); ++i) crab_params::normalize(g_params, g_params.def(i).id);
  log_post(LOG_INFO, "%s fw %s board %s, 18 x STS3215, %d stored params", comms::device_name(), CRAB_FW_VERSION,
           PX_BOARD_NAME, loaded);
  if (!g_params.valid()) log_post(LOG_ERROR, "crab param table is malformed");
  if (rr == ESP_RST_BROWNOUT) log_post(LOG_WARN, "reset by BROWNOUT: check battery/wiring");
  if (rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_PANIC)
    log_post(LOG_WARN, "previous reset: watchdog/panic (reason %d)", (int)rr);

  boot_faults |= control_begin();  // IMU + servo bus (all servos limp)
  {
    SupLock l;
    g_sup.begin(millis(), boot_faults);
  }
  xTaskCreatePinnedToCore(control_task, "control", 8192, nullptr, 20, nullptr, 1);
  xTaskCreatePinnedToCore(comms::task, "comms", 8192, nullptr, 5, nullptr, 0);
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }
