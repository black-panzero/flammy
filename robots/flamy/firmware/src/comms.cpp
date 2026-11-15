#include "comms.h"
#include "control.h"

#include <Arduino.h>
#include <stdarg.h>

#include "battery.h"
#include "flamy_config.h"
#include "fwp1.h"
#include "links.h"
#include "params_nvs.h"
#include "shared.h"
#include "status_led.h"

using namespace fwp1;

namespace {

struct LogMsg {
  uint8_t level;
  char text[LOG_TEXT_MAX + 1];
};

QueueHandle_t g_logq = nullptr;
uint8_t g_seq = 0;  // robot's rolling seq; only the comms task sends
Battery g_battery;
StatusLed g_led;
bool g_has_encoders = false;

// Pending "send all params" per destination (HELLO / PARAM_GET 0xFF).
struct Dump {
  bool active = false;
  uint8_t next = 1;
  ReplyTo to;
};
constexpr int N_DUMPS = 2 + UDP_MAX_SUBSCRIBERS + 1;
Dump g_dumps[N_DUMPS];

// Encode a robot frame. Returns frame length.
size_t make(uint8_t* out, uint8_t type, const uint8_t* payload, size_t len) {
  return encode(out, MAX_FRAME, type, g_seq++, SRC_ROBOT, payload, len);
}

bool send_to(const ReplyTo& to, const uint8_t* frame, size_t n) {
  switch (to.link) {
    case LINK_BLE: return link_ble::send(frame, n);
    case LINK_UDP: return link_udp::send_to(to.peer, frame, n);
    case LINK_SERIAL: return link_serial::send(frame, n);
  }
  return false;
}

void send_all(const uint8_t* frame, size_t n, uint32_t now) {
  link_ble::send(frame, n);
  link_udp::broadcast(frame, n, now);
  if (link_serial::client_active(now)) link_serial::send(frame, n);
}

void reply(const ReplyTo& to, uint8_t type, const uint8_t* payload, size_t len) {
  uint8_t f[MAX_FRAME];
  size_t n = make(f, type, payload, len);
  if (n) send_to(to, f, n);
}

void reply_ack(const ReplyTo& to, uint8_t acked_type, uint8_t acked_seq, uint8_t status) {
  uint8_t p[ACK_LEN];
  build_ack(p, acked_type, acked_seq, status);
  reply(to, T_ACK, p, ACK_LEN);
}

void reply_param(const ReplyTo& to, uint8_t id) {
  uint8_t p[PARAM_LEN];
  build_param(p, id, g_params.get(id));
  reply(to, T_PARAM, p, PARAM_LEN);
}

void reply_info(const ReplyTo& to) {
  uint8_t p[INFO_LEN];
  build_info(p, FLAMY_BOARD_ID, FLAMY_MOTOR_ID, comms_caps(), FLAMY_FW_VERSION, g_device_name);
  reply(to, T_INFO, p, INFO_LEN);
}

void start_dump(const ReplyTo& to) {
  int free_slot = -1;
  for (int i = 0; i < N_DUMPS; ++i) {
    Dump& d = g_dumps[i];
    if (d.active && d.to.link == to.link && d.to.peer == to.peer) { d.next = 1; return; }
    if (!d.active && free_slot < 0) free_slot = i;
  }
  if (free_slot < 0) free_slot = 0;
  g_dumps[free_slot].active = true;
  g_dumps[free_slot].next = 1;
  g_dumps[free_slot].to = to;
}

// Paced: a few PARAM frames per loop so BLE buffers never overflow.
void service_dumps() {
  for (auto& d : g_dumps) {
    if (!d.active) continue;
    for (int k = 0; k < 3 && d.next <= params::COUNT; ++k) {
      uint8_t p[PARAM_LEN], f[MAX_FRAME];
      build_param(p, d.next, g_params.get(d.next));
      size_t n = make(f, T_PARAM, p, PARAM_LEN);
      if (!send_to(d.to, f, n)) break;  // retry next loop (BLE congestion / MTU)
      ++d.next;
    }
    if (d.next > params::COUNT) d.active = false;
  }
}

// Motors may be running (balancing or a get-up / rest-down skill): no flash writes.
bool robot_balancing() {
  SupLock l;
  const uint8_t st = g_sup.state();
  return st == ST_BALANCING || st == ST_GETTING_UP || st == ST_LOWERING;
}

void handle_frame(const uint8_t* buf, size_t n, ReplyTo to, uint32_t now) {
  Frame f;
  if (decode(buf, n, &f) != DEC_OK) return;
  if (to.link == LINK_SERIAL) link_serial::mark_client(now);
  if (to.link == LINK_UDP && (f.type == T_HELLO || f.type == T_HEARTBEAT))
    to.peer = link_udp::subscribe(to.peer, now);

  // Safety / ownership first (also records activity for every frame).
  safety::RxResult r;
  {
    SupLock l;
    r = g_sup.on_frame(now, f.src, f.type, f.payload, f.len);
  }
  if (r.ack) reply_ack(to, f.type, f.seq, r.status);

  switch (f.type) {
    case T_HELLO: {
      uint8_t role;
      char name[17];
      if (!parse_hello(f.payload, f.len, &role, name)) {
        reply_ack(to, f.type, f.seq, ACK_BAD_PAYLOAD);
        break;
      }
      reply_info(to);
      start_dump(to);
      log_post(LOG_INFO, "hello from '%s' (role %u) via %s", name, role,
               to.link == LINK_BLE ? "BLE" : to.link == LINK_UDP ? "UDP" : "serial");
      log_post(LOG_INFO, "Wi-Fi status: %s", link_udp::status_text());
    } break;
    case T_PARAM_SET: {
      uint8_t id;
      float v;
      if (!parse_param(f.payload, f.len, &id, &v) || !params::find(id)) {
        reply_ack(to, f.type, f.seq, ACK_BAD_PAYLOAD);
        break;
      }
      g_params.set(id, v);
      reply_param(to, id);  // the clamped, applied value
    } break;
    case T_PARAM_GET: {
      uint8_t id;
      if (!parse_u8(f.payload, f.len, &id)) {
        reply_ack(to, f.type, f.seq, ACK_BAD_PAYLOAD);
      } else if (id == params::ALL) {
        start_dump(to);
      } else if (params::find(id)) {
        reply_param(to, id);
      } else {
        reply_ack(to, f.type, f.seq, ACK_BAD_PAYLOAD);
      }
    } break;
    case T_PARAM_SAVE:
      // NVS writes stall the flash cache on both cores: never while balancing.
      if (robot_balancing()) {
        reply_ack(to, f.type, f.seq, ACK_REFUSED);
        log_post(LOG_WARN, "PARAM_SAVE refused while balancing: disarm first");
      } else {
        bool ok = params_save(g_params);
        reply_ack(to, f.type, f.seq, ok ? ACK_OK : ACK_REFUSED);
        log_post(ok ? LOG_INFO : LOG_ERROR, ok ? "params saved" : "params save failed");
      }
      break;
    case T_WIFI_SET: {
      char ssid[33], pass[65];
      if (!parse_wifi_set(f.payload, f.len, ssid, pass)) {
        reply_ack(to, f.type, f.seq, ACK_BAD_PAYLOAD);
      } else if (robot_balancing()) {
        reply_ack(to, f.type, f.seq, ACK_REFUSED);
        log_post(LOG_WARN, "WIFI_SET refused while balancing");
      } else if (ssid[0] == 0) {  // forget the network -> soft-AP
        bool ok = wifi_creds_clear();
        reply_ack(to, f.type, f.seq, ok ? ACK_OK : ACK_REFUSED);
        log_post(ok ? LOG_INFO : LOG_ERROR, ok ? "Wi-Fi credentials cleared" : "Wi-Fi clear failed");
        if (ok) link_udp::forget();
      } else {
        bool ok = wifi_creds_save(ssid, pass);
        reply_ack(to, f.type, f.seq, ok ? ACK_OK : ACK_REFUSED);
        if (ok) link_udp::reconfigure(ssid, pass);
      }
    } break;
    case T_EMOTE_LED: {
      Emote e;
      if (!parse_emote(f.payload, f.len, &e)) reply_ack(to, f.type, f.seq, ACK_BAD_PAYLOAD);
      else g_led.emote(e.r, e.g, e.b, e.pattern, now);
    } break;
    default:
      break;  // control types handled by the supervisor above; others ignored
  }
}

void send_state(uint32_t now) {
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
  uint8_t p[STATE_LEN], f[MAX_FRAME];
  build_state(p, s);
  size_t n = make(f, T_STATE, p, STATE_LEN);
  send_all(f, n, now);

  Imu m;
  m.t_ms = t.t_ms;
  m.ax = t.ax;
  m.ay = t.ay;
  m.az = t.az;
  m.gx = t.gx;
  m.gy = t.gy;
  m.gz = t.gz;
  m.pitch = t.pitch_deg;
  m.roll = t.roll_deg;
  m.accel_trust = t.accel_trust;
  uint8_t pi[IMU_LEN];
  build_imu(pi, m);
  n = make(f, T_IMU, pi, IMU_LEN);
  send_all(f, n, now);

  Actuators a;
  a.t_ms = t.t_ms;
  a.thrust_l = t.thrust_l;
  a.thrust_r = t.thrust_r;
  a.duty_l = t.duty_l;
  a.duty_r = t.duty_r;
  a.stand_deg = t.stand_deg;
  a.stand_cmd_deg = t.stand_cmd_deg;
  a.phase = t.phase;
  a.skill_id = t.skill_id;
  a.skill_t_ms = t.skill_t_ms;
  a.has_front = t.has_front;  // 24 bytes with a front kickstand, else the 20-byte payload
  a.front_stand_deg = t.front_stand_deg;
  a.front_stand_cmd_deg = t.front_stand_cmd_deg;
  uint8_t pa[ACTUATORS_FRONT_LEN];
  const size_t pal = build_actuators(pa, a);
  n = make(f, T_ACTUATORS, pa, pal);
  send_all(f, n, now);
}

// JOINTS (manifest joints: [stand_joint, front_stand_joint]) at <= 20 Hz, estimated angles in rad.
// Without a front kickstand only [stand_joint] is sent, as before.
void send_joints(uint32_t now) {
  const Telemetry t = telemetry_read();
  if (PIN_STAND < 0 && !t.has_front) return;
  const double rad[2] = {t.stand_deg * 0.017453292519943295, t.front_stand_deg * 0.017453292519943295};
  uint8_t p[1 + 2 * 2], f[MAX_FRAME];
  size_t pl = build_joints(p, rad, t.has_front ? 2 : 1);
  size_t n = make(f, T_JOINTS, p, pl);
  send_all(f, n, now);
}

void drain_logs(uint32_t now) {
  LogMsg m;
  int budget = 4;
  while (budget-- > 0 && g_logq && xQueueReceive(g_logq, &m, 0) == pdTRUE) {
    uint8_t p[MAX_PAYLOAD], f[MAX_FRAME];
    size_t pl = build_log(p, m.level, m.text, LOG_TEXT_MAX);
    size_t n = make(f, T_LOG, p, pl);
    send_all(f, n, now);
    if (!link_serial::client_active(now)) {
      static const char* tag[] = {"D", "I", "W", "E"};
      char line[LOG_TEXT_MAX + 24];
      snprintf(line, sizeof line, "[%7lu %s] %s", (unsigned long)now, tag[m.level & 3], m.text);
      link_serial::text(line);
    }
  }
}

// Turn the supervisor's transition/refusal events into LOG frames.
void watch_supervisor() {
  static uint32_t seen = 0;
  const char* ev;
  uint32_t n;
  int level;
  {
    SupLock l;
    n = g_sup.event_counter();
    ev = g_sup.last_event();  // points to a string literal: safe after unlock
    level = g_sup.last_event_level();
  }
  if (n != seen) {
    seen = n;
    log_post(level >= safety::EVENT_WARN ? LOG_WARN : LOG_INFO, "%s", ev);
  }
}

// Disable the drivers in hardware if the control loop stops ticking.
// Only armed in motor-enabled states, so boot and NVS writes (motors off)
// cannot trip it.
uint32_t g_wd_last_change = 0;
void stall_watchdog(uint32_t now) {
  static uint32_t last_tick = 0;
  static bool tripped = false;
  const Telemetry t = telemetry_read();
  const bool moving = t.state == ST_BALANCING || t.state == ST_WHEELS_TEST ||
                      t.state == ST_GETTING_UP || t.state == ST_LOWERING;
  if (t.tick != last_tick || !moving) {
    if (tripped && t.tick != last_tick && g_motors_init_ok) {
      g_motor_ok = true;  // the loop runs again (the supervisor has disarmed): arming is possible without a reboot
      log_post(LOG_INFO, "control loop running again: arm to continue");
    }
    last_tick = t.tick;
    g_wd_last_change = now;
    tripped = false;
    return;
  }
  if (!tripped && (int32_t)(now - g_wd_last_change) > CONTROL_STALL_MS) {
    tripped = true;
#if defined(FLAMY_MOTOR_DC)
    digitalWrite(PIN_EN, LOW);   // DRV8833 nSLEEP / TB6612 STBY: low = off
#else
    digitalWrite(PIN_EN, HIGH);  // A4988/DRV8825 ~EN: high = off
#endif
    g_motor_ok = false;
    log_post(LOG_ERROR, "control loop stalled > %d ms: motors off, disarmed", CONTROL_STALL_MS);
  }
}

}  // namespace

void log_post(uint8_t level, const char* fmt, ...) {
  if (!g_logq) return;
  LogMsg m;
  m.level = level;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(m.text, sizeof m.text, fmt, ap);
  va_end(ap);
  xQueueSend(g_logq, &m, 0);  // drop if full: never block the caller
}

uint8_t comms_caps() {
  uint8_t c = CAP_WIFI;
  if (FLAMY_BLE) c |= CAP_BLE;
  if (g_has_encoders) c |= CAP_ENCODERS;
  if (PIN_LED >= 0) c |= CAP_LED;
  if (PIN_VBAT >= 0) c |= CAP_BATTERY;
  return c;
}

void comms_set_encoders(bool on) { g_has_encoders = on; }

void comms_begin() {
  g_logq = xQueueCreate(16, sizeof(LogMsg));
  link_serial::begin(SERIAL_BAUD);
  g_battery.begin(PIN_VBAT);
  g_led.begin(PIN_LED, FLAMY_LED_IS_RGB && PIN_LED >= 0);
}

void comms_task(void*) {
  if (FLAMY_BLE) {
    if (link_ble::begin(g_device_name)) log_post(LOG_INFO, "BLE advertising as %s", g_device_name);
    else log_post(LOG_ERROR, "BLE init failed");
  }
  link_udp::begin(g_device_name);

  uint8_t buf[MAX_FRAME + 8];
  uint32_t next_telem = 0, next_batt = 0, next_led = 0, next_joints = 0;
  for (;;) {
    const uint32_t now = millis();
    size_t n;
    uint8_t peer = 0;
    // Drain inputs (bounded per pass so telemetry keeps its rate).
    for (int k = 0; k < 8 && (n = link_ble::poll(buf, sizeof buf)) > 0; ++k)
      handle_frame(buf, n, ReplyTo{LINK_BLE, 0}, now);
    for (int k = 0; k < 8 && (n = link_udp::poll(buf, sizeof buf, &peer, now)) > 0; ++k)
      handle_frame(buf, n, ReplyTo{LINK_UDP, peer}, now);
    for (int k = 0; k < 8 && (n = link_serial::poll(buf, sizeof buf)) > 0; ++k)
      handle_frame(buf, n, ReplyTo{LINK_SERIAL, 0}, now);

    service_dumps();
    link_udp::loop(now, robot_balancing());
    stall_watchdog(now);
    watch_supervisor();

    if ((int32_t)(now - next_telem) >= 0) {
      const float hz = g_params.get(params::TELEM_HZ);
      next_telem = now + (uint32_t)(1000.0f / (hz > 0 ? hz : 50.0f));
      send_state(now);
    }
    if ((int32_t)(now - next_joints) >= 0) {
      next_joints = now + 50;
      send_joints(now);
    }
    if ((int32_t)(now - next_batt) >= 0) {
      next_batt = now + 100;
      g_vbat_mv = g_battery.update(g_params.get(params::VBAT_SCALE));
    }
    if ((int32_t)(now - next_led) >= 0) {
      next_led = now + 40;
      const Telemetry t = telemetry_read();
      g_led.update(t.state, t.faults, now);
    }
    if (g_frame_save_pending) {
      // Set by the control task with the motors off (imu_cal), so a flash write is safe.
      const uint8_t what = g_frame_save_pending;
      g_frame_save_pending = 0;
      bool ok = control_save_frame();
      if (what == 1) ok &= params_save(g_params);  // pitch_trim_deg = 0 belongs to the new frame
      g_wd_last_change = millis();
      log_post(ok ? LOG_INFO : LOG_ERROR, ok ? "IMU mounting saved" : "IMU mounting save failed");
    }
    if (g_calib_save_pending) {
      // Only reached in CALIBRATING -> IDLE (motors off), so a flash write is safe.
      bool ok = control_save_bias();
      g_calib_save_pending = false;
      g_wd_last_change = millis();
      log_post(ok ? LOG_INFO : LOG_ERROR, ok ? "gyro bias saved to NVS" : "gyro bias save failed");
    }
    drain_logs(now);
    vTaskDelay(1);  // 1 ms tick: input latency <= ~1-2 ms
  }
}
