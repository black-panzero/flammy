// Comms task shared by every robot (core 0): links, FWP1 dispatch, parameter
// table (HELLO dump, PARAM_SET/GET/SAVE), WIFI_SET, EMOTE_LED, logs, battery,
// status LED. The robot plugs in through comms::Robot: control frames go to
// its supervisor, telemetry comes from its control task. ESP32/Arduino only.
//
//   setup():  comms::begin(cfg)        serial + log queue + battery + LED
//             ... robot init, supervisor begin ...
//             xTaskCreatePinnedToCore(comms::task, "comms", 8192, nullptr, 5, nullptr, 0)
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "fwp1.h"
#include "links.h"
#include "params_core.h"
#include "safety_core.h"

namespace comms {

// Robot callback interface. Every method is called from the comms task.
class Robot {
 public:
  virtual ~Robot() {}
  // Feed one received frame to the robot's supervisor (take its lock inside).
  // Called for EVERY valid frame (activity / ownership bookkeeping); the
  // result's ACK is sent back to the sender. STAND / SKILL / robot types land
  // here too.
  virtual safety_core::RxResult on_frame(uint32_t now_ms, const fwp1::Frame& f) = 0;
  // Flash writes stall both cores: false while the motors run.
  virtual bool nvs_write_allowed() = 0;
  // INFO fields: fwp1::Board / fwp1::Motor / fwp1::Caps (comms ORs in BLE,
  // Wi-Fi, LED and battery from its config).
  virtual uint8_t info_motor() = 0;
  virtual uint8_t info_caps() { return 0; }
  // Telemetry rate (param telem_hz or a constant) and the frames themselves:
  // build STATE / IMU / ACTUATORS / JOINTS and send each with comms::broadcast().
  virtual float telem_hz() { return 50.0f; }
  virtual void send_telemetry(uint32_t now_ms) = 0;
  // Robot state and faults for the status LED.
  virtual void led_state(uint8_t* state, uint8_t* faults) = 0;
  // Supervisor event counter + text (string literal), turned into LOG frames.
  virtual uint32_t last_event(const char** text) = 0;
  // Battery divider ratio (pack mV = pin mV x scale).
  virtual float vbat_scale() = 0;
  // A parameter was set (PARAM_SET) or loaded.
  virtual void on_param_changed(uint8_t id) { (void)id; }
  // Called every comms loop (~1 kHz): stall watchdog, deferred NVS writes, ...
  virtual void loop(uint32_t now_ms) { (void)now_ms; }
};

struct Config {
  links::Config link;            // name is filled in by begin() when name_prefix is set
  const char* name_prefix = "";  // "Flamy" -> device name "Flamy-XXXX" (last 2 MAC bytes)
  const char* fw_version = "0.0.0";
  int pin_vbat = -1;
  int pin_led = -1;
  bool led_rgb = false;
  params_core::Store* params = nullptr;
  Robot* robot = nullptr;
};

// Call from setup() before any log_post you want to keep.
void begin(const Config& cfg);
// The comms task body (never returns).
void task(void* arg);

const char* device_name();
float vbat_mv();  // filtered pack voltage, 0 if no battery pin
uint8_t caps();   // INFO caps as sent
// Send one robot frame on every link with a client (BLE, UDP subscribers, serial client).
void broadcast(uint8_t type, const uint8_t* payload, size_t len, uint32_t now_ms);

}  // namespace comms
