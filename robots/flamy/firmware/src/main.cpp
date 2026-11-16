// Flamy firmware entry point.
//   core 1: control_task  (200 Hz, priority 20)  -- core 0 on single-core C3/S2
//   core 0: comms_task    (BLE/UDP/serial, telemetry, logs, battery, LED)
#if defined(FLAMY_BROWNOUT_DET_OFF)
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"
#endif
#include <Arduino.h>
#include <esp_mac.h>
#include <esp_system.h>

#include "comms.h"
#include "flamy_config.h"
#include "control.h"
#include "fwp1.h"
#include "params_nvs.h"
#include "shared.h"

// ------------------------------------------------------------ shared state
params::Store g_params;
safety::Supervisor g_sup;
portMUX_TYPE g_sup_mux = portMUX_INITIALIZER_UNLOCKED;
char g_device_name[17] = "Flamy";
volatile float g_vbat_mv = 0;
volatile bool g_motor_ok = true;
volatile bool g_motors_init_ok = true;
volatile bool g_calib_save_pending = false;
volatile uint8_t g_frame_save_pending = 0;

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

// ------------------------------------------------------------ setup
void setup() {
#if defined(FLAMY_BROWNOUT_DET_OFF)
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);  // see the flamy_shell_esp32dev build: supply dips reset the board
#endif
  // Drivers off before anything else (EN floats until configured; the
  // driver boards' own pull-ups/pull-downs keep them off meanwhile).
  pinMode(PIN_EN, OUTPUT);
#if defined(FLAMY_MOTOR_DC)
  digitalWrite(PIN_EN, LOW);
#else
  digitalWrite(PIN_EN, HIGH);
#endif

  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  snprintf(g_device_name, sizeof g_device_name, "Flamy-%02X%02X", mac[4], mac[5]);

  comms_begin();  // serial + log queue first, so boot messages are kept

  uint8_t boot_faults = 0;
  const esp_reset_reason_t rr = esp_reset_reason();
  if (rr == ESP_RST_BROWNOUT) boot_faults |= fwp1::F_BROWNOUT;

  const int loaded = params_load(g_params);
  log_post(fwp1::LOG_INFO, "%s fw %s board %s motor %s, %d stored params", g_device_name,
           FLAMY_FW_VERSION, FLAMY_BOARD_NAME, FLAMY_MOTOR_ID ? "dc" : "stepper", loaded);
  if (rr == ESP_RST_BROWNOUT) log_post(fwp1::LOG_WARN, "reset by BROWNOUT: check battery/wiring");
  if (rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_PANIC)
    log_post(fwp1::LOG_WARN, "previous reset: watchdog/panic (reason %d)", (int)rr);

  boot_faults |= control_begin();
  comms_set_encoders(control_has_encoders());
  {
    SupLock l;
    g_sup.begin(millis(), boot_faults);
  }
  control_attach_supervisor();

#if CONFIG_FREERTOS_UNICORE || (portNUM_PROCESSORS == 1)
  const BaseType_t control_core = 0;
  const BaseType_t comms_core = 0;
#else
  const BaseType_t control_core = 1;
  const BaseType_t comms_core = 0;
#endif
  xTaskCreatePinnedToCore(control_task, "control", 6144, nullptr, 20, nullptr, control_core);
  xTaskCreatePinnedToCore(comms_task, "comms", 8192, nullptr, 5, nullptr, comms_core);
}

void loop() {
  // Everything runs in the two tasks above; the Arduino loop task just idles.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
