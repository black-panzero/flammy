#include "comms.h"

#if defined(ARDUINO)

#include <Arduino.h>
#include <esp_mac.h>
#include <stdarg.h>

#include "battery.h"
#include "params_nvs.h"
#include "status_led.h"

using namespace fwp1;

namespace {

struct LogMsg {
  uint8_t level;
  char text[links::LOG_TEXT_MAX + 1];
};

comms::Config g_cfg;
char g_name[17] = "Robot";
QueueHandle_t g_logq = nullptr;
uint8_t g_seq = 0;  // robot's rolling seq; only the comms task sends
Battery g_battery;
StatusLed g_led;
volatile float g_vbat = 0;

// Pending "send all params" per destination (HELLO / PARAM_GET 0xFF).
struct Dump {
  bool active = false;
  uint8_t next = 0;  // table index
  ReplyTo to;
};
constexpr int N_DUMPS = 2 + links::UDP_MAX_SUBSCRIBERS + 1;
Dump g_dumps[N_DUMPS];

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
  build_param(p, id, g_cfg.params->get(id));
  reply(to, T_PARAM, p, PARAM_LEN);
}

void reply_info(const ReplyTo& to) {
  uint8_t p[INFO_LEN];
  build_info(p, PX_BOARD_ID, g_cfg.robot->info_motor(), comms::caps(), g_cfg.fw_version, g_name);
  reply(to, T_INFO, p, INFO_LEN);
}

void start_dump(const ReplyTo& to) {
  int free_slot = -1;
  for (int i = 0; i < N_DUMPS; ++i) {
    Dump& d = g_dumps[i];
    if (d.active && d.to.link == to.link && d.to.peer == to.peer) { d.next = 0; return; }
    if (!d.active && free_slot < 0) free_slot = i;
  }
  if (free_slot < 0) free_slot = 0;
  g_dumps[free_slot].active = true;
  g_dumps[free_slot].next = 0;
  g_dumps[free_slot].to = to;
}

// Paced: a few PARAM frames per loop so BLE buffers never overflow.
void service_dumps() {
  const params_core::Store& ps = *g_cfg.params;
  for (auto& d : g_dumps) {
    if (!d.active) continue;
    for (int k = 0; k < 3 && d.next < ps.count(); ++k) {
      const uint8_t id = ps.def(d.next).id;
      uint8_t p[PARAM_LEN], f[MAX_FRAME];
      build_param(p, id, ps.get(id));
      size_t n = make(f, T_PARAM, p, PARAM_LEN);
      if (!send_to(d.to, f, n)) break;  // retry next loop (BLE congestion / MTU)
      ++d.next;
    }
    if (d.next >= ps.count()) d.active = false;
  }
}

void handle_frame(const uint8_t* buf, size_t n, ReplyTo to, uint32_t now) {
  Frame f;
  if (decode(buf, n, &f) != DEC_OK) return;
  if (to.link == LINK_SERIAL) link_serial::mark_client(now);
  if (to.link == LINK_UDP && (f.type == T_HELLO || f.type == T_HEARTBEAT))
    to.peer = link_udp::subscribe(to.peer, now);

  // Safety / ownership first (also records activity for every frame).
  const safety_core::RxResult r = g_cfg.robot->on_frame(now, f);
  if (r.ack) reply_ack(to, f.type, f.seq, r.status);

  params_core::Store& ps = *g_cfg.params;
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
    } break;
    case T_PARAM_SET: {
      uint8_t id;
      float v;
      if (!parse_param(f.payload, f.len, &id, &v) || !ps.known(id)) {
        reply_ack(to, f.type, f.seq, ACK_BAD_PAYLOAD);  // unknown ids: ACK 2
        break;
      }
      ps.set(id, v);
      g_cfg.robot->on_param_changed(id);
      reply_param(to, id);  // the clamped, applied value
    } break;
    case T_PARAM_GET: {
      uint8_t id;
      if (!parse_u8(f.payload, f.len, &id)) {
        reply_ack(to, f.type, f.seq, ACK_BAD_PAYLOAD);
      } else if (id == params_core::ALL) {
        start_dump(to);
      } else if (ps.known(id)) {
        reply_param(to, id);
      } else {
        reply_ack(to, f.type, f.seq, ACK_BAD_PAYLOAD);
      }
    } break;
    case T_PARAM_SAVE:
      // NVS writes stall the flash cache on both cores: never while the motors run.
      if (!g_cfg.robot->nvs_write_allowed()) {
        reply_ack(to, f.type, f.seq, ACK_REFUSED);
        log_post(LOG_WARN, "PARAM_SAVE refused while the motors run: disarm first");
      } else {
        bool ok = params_nvs::save(g_cfg.link.nvs_prefix, ps);
        reply_ack(to, f.type, f.seq, ok ? ACK_OK : ACK_REFUSED);
        log_post(ok ? LOG_INFO : LOG_ERROR, ok ? "params saved" : "params save failed");
      }
      break;
    case T_WIFI_SET: {
      char ssid[33], pass[65];
      if (!parse_wifi_set(f.payload, f.len, ssid, pass)) {
        reply_ack(to, f.type, f.seq, ACK_BAD_PAYLOAD);
      } else if (!g_cfg.robot->nvs_write_allowed()) {
        reply_ack(to, f.type, f.seq, ACK_REFUSED);
        log_post(LOG_WARN, "WIFI_SET refused while the motors run");
      } else {
        bool ok = params_nvs::wifi_save(g_cfg.link.nvs_prefix, ssid, pass);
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
      break;  // control / robot types handled by the robot above
  }
}

void drain_logs(uint32_t now) {
  LogMsg m;
  int budget = 4;
  while (budget-- > 0 && g_logq && xQueueReceive(g_logq, &m, 0) == pdTRUE) {
    uint8_t p[MAX_PAYLOAD], f[MAX_FRAME];
    size_t pl = build_log(p, m.level, m.text, links::LOG_TEXT_MAX);
    size_t n = make(f, T_LOG, p, pl);
    send_all(f, n, now);
    if (!link_serial::client_active(now)) {
      static const char* tag[] = {"D", "I", "W", "E"};
      char line[links::LOG_TEXT_MAX + 24];
      snprintf(line, sizeof line, "[%7lu %s] %s", (unsigned long)now, tag[m.level & 3], m.text);
      link_serial::text(line);
    }
  }
}

// Turn the supervisor's transition/refusal events into LOG frames.
void watch_events() {
  static uint32_t seen = 0;
  const char* ev = "";
  const uint32_t n = g_cfg.robot->last_event(&ev);
  if (n != seen) {
    seen = n;
    log_post(LOG_INFO, "%s", ev);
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

namespace comms {

const char* device_name() { return g_name; }
float vbat_mv() { return g_vbat; }

uint8_t caps() {
  uint8_t c = CAP_WIFI | g_cfg.robot->info_caps();
  if (PX_BLE) c |= CAP_BLE;
  if (g_cfg.pin_led >= 0) c |= CAP_LED;
  if (g_cfg.pin_vbat >= 0) c |= CAP_BATTERY;
  return c;
}

void broadcast(uint8_t type, const uint8_t* payload, size_t len, uint32_t now) {
  uint8_t f[MAX_FRAME];
  size_t n = make(f, type, payload, len);
  if (n) send_all(f, n, now);
}

void begin(const Config& cfg) {
  g_cfg = cfg;
  if (cfg.name_prefix && cfg.name_prefix[0]) {
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(g_name, sizeof g_name, "%s-%02X%02X", cfg.name_prefix, mac[4], mac[5]);
  } else {
    strncpy(g_name, cfg.link.name, sizeof g_name - 1);
    g_name[sizeof g_name - 1] = 0;
  }
  g_cfg.link.name = g_name;
  g_logq = xQueueCreate(16, sizeof(LogMsg));
  link_serial::begin(cfg.link.serial_baud);
  g_battery.begin(cfg.pin_vbat);
  g_led.begin(cfg.pin_led, cfg.led_rgb && cfg.pin_led >= 0);
}

void task(void*) {
  if (PX_BLE) {
    if (link_ble::begin(g_name)) log_post(LOG_INFO, "BLE advertising as %s", g_name);
    else log_post(LOG_ERROR, "BLE init failed");
  }
  link_udp::begin(g_cfg.link);

  uint8_t buf[MAX_FRAME + 8];
  uint32_t next_telem = 0, next_batt = 0, next_led = 0;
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
    link_udp::loop(now);
    g_cfg.robot->loop(now);
    watch_events();

    if ((int32_t)(now - next_telem) >= 0) {
      const float hz = g_cfg.robot->telem_hz();
      next_telem = now + (uint32_t)(1000.0f / (hz > 0 ? hz : 50.0f));
      g_cfg.robot->send_telemetry(now);
    }
    if ((int32_t)(now - next_batt) >= 0) {
      next_batt = now + 100;
      g_vbat = g_battery.update(g_cfg.robot->vbat_scale());
    }
    if ((int32_t)(now - next_led) >= 0) {
      next_led = now + 40;
      uint8_t st = 0, faults = 0;
      g_cfg.robot->led_state(&st, &faults);
      g_led.update(st, faults, now);
    }
    drain_logs(now);
    vTaskDelay(1);  // 1 ms tick: input latency <= ~1-2 ms
  }
}

}  // namespace comms

#endif  // ARDUINO
