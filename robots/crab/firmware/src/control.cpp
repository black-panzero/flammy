// Crab control task, core 1, 100 Hz (vTaskDelayUntil, FreeRTOS tick = 1 kHz):
//   IMU -> tilt filter -> supervisor -> motion layer (gait + IK) -> STS3215 bus
// Mirrors robots/crab/sim/crab_sim.py CrabSim._control. The bus is half duplex at 1 Mbaud:
//   even ticks: SYNC WRITE of 18 goal positions + speeds (152 B, 1.5 ms)      -> 50 Hz
//   ticks 1, 6 (mod 10): SYNC READ of position/speed/load/voltage/temp (~4 ms) -> 20 Hz
// Gait, motion and supervisor ramps use the nominal dt = 1 / CRAB_CONTROL_HZ exactly like the sim
// (vTaskDelayUntil keeps the average period); loop_us reports the measured period.
#include <Arduino.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>

#include "board_pins.h"
#include "comms.h"
#include "comp_filter.h"
#include "crab_config.h"
#include "crab_gait.h"
#include "crab_ik.h"
#include "crab_params.h"
#include "crab_skills.h"
#include "fwp1.h"
#include "imu_mpu6050.h"
#include "links.h"
#include "servo_port.h"
#include "shared.h"
#include "sts3215.h"

using namespace crab;

namespace {

constexpr double DT = 1.0 / CRAB_CONTROL_HZ;

Mpu6050 g_imu;
imu_math::TiltFilter g_filter;
Kinematics g_kin;
GaitEngine g_gait(g_kin);
Motion g_motion(g_kin, g_gait);
UartServoPort g_port;
sts::Bus g_bus(g_port, SERVO_REPLY_TIMEOUT_US);

uint8_t g_ids[JOINTS];
int g_dir[JOINTS];
const int g_off[JOINTS] = CRAB_SERVO_OFFSETS;
double g_q_meas[JOINTS];
uint32_t g_fb_ms[JOINTS];  // last good feedback per servo
bool g_present[JOINTS];    // answered the boot ping
uint8_t g_volt_dv[JOINTS], g_temp_c[JOINTS];
char g_lost_msg[JOINTS][48];
char g_hot_msg[JOINTS][48];
bool g_use_sync_read = true;
int g_sync_fail = 0;
int g_rr = 0;  // round-robin index for the READ fallback
bool g_torque = false;
uint32_t g_torque_sent_ms = 0;
double g_q_written[JOINTS];
SkillRunner g_skills;  // setup skills (SKILL 64-67)

// servo_scan's view of the bus: ping, then one feedback read
class BusReader : public ServoReader {
 public:
  bool read(uint8_t id, ServoReading* r) override {
    uint8_t err = 0;
    if (!g_bus.ping(id, &err)) return false;
    sts::Feedback f;
    if (!g_bus.read_feedback(id, &f)) return false;
    r->pos = f.position;
    r->volt = f.voltage_dv / 10.0f;
    r->temp_c = f.temp_c;
    r->error = err;
    return true;
  }
};
BusReader g_reader;

// gyro calibration over the supervisor's CALIBRATING window (2 s)
double g_cal_sum[3];
float g_cal_min[3], g_cal_max[3];
int g_cal_n = 0;
float g_new_bias[3] = {0, 0, 0};

inline float P(uint8_t id) { return g_params.get(id); }

GaitConfig gait_cfg() {
  GaitConfig c;
  c.step_height_mm = P(crab_params::STEP_HEIGHT_MM);
  c.stride_mm = P(crab_params::STRIDE_MM);
  c.body_height_mm = P(crab_params::BODY_HEIGHT_MM);
  c.cycle_s = P(crab_params::CYCLE_S);
  return c;
}

SupConfig sup_cfg() {
  SupConfig c;
  c.max_speed_mm_s = P(crab_params::MAX_SPEED_MM_S);
  c.max_turn_mrad_s = P(crab_params::MAX_TURN_MRAD_S);
  c.cmd_timeout_ms = P(crab_params::CMD_TIMEOUT_MS);
  return c;
}

void apply_feedback(int k, const sts::Feedback& f, uint32_t now) {
  g_q_meas[k] = sts::steps_to_rad(f.position, g_dir[k], g_off[k]);
  g_volt_dv[k] = f.voltage_dv;
  g_temp_c[k] = f.temp_c;
  g_fb_ms[k] = now;
}

void read_feedback(uint32_t now) {
  if (g_use_sync_read) {
    sts::Feedback fb[JOINTS];
    bool ok[JOINTS];
    const int n = g_bus.sync_read_feedback(g_ids, JOINTS, fb, ok);
    for (int k = 0; k < JOINTS; ++k)
      if (ok[k]) apply_feedback(k, fb[k], now);
    if (n > 0) {
      g_sync_fail = 0;
    } else if (++g_sync_fail >= 10) {
      // Older STS firmware has no SYNC READ: fall back to plain READs, round robin.
      for (int k = 0; k < JOINTS; ++k)
        if (g_present[k]) {
          g_use_sync_read = false;
          log_post(fwp1::LOG_WARN, "servo SYNC READ unanswered: using round-robin READ");
          break;
        }
      g_sync_fail = 0;
    }
  } else {
    for (int j = 0; j < 3; ++j) {  // 3 servos per slot: every servo at ~3 Hz
      const int k = g_rr;
      g_rr = (g_rr + 1) % JOINTS;
      sts::Feedback f;
      if (g_bus.read_feedback(g_ids[k], &f)) apply_feedback(k, f, now);
    }
  }
}

void write_goals(const double* q) {
  int16_t pos[JOINTS];
  uint16_t spd[JOINTS];
  uint8_t acc[JOINTS];
  const double period = (double)SERVO_WRITE_DIV / CRAB_CONTROL_HZ;
  for (int k = 0; k < JOINTS; ++k) {
    pos[k] = sts::rad_to_steps(q[k], g_dir[k], g_off[k]);
    spd[k] = sts::speed_for(q[k] - g_q_written[k], period, SERVO_SPEED_MARGIN, SERVO_SPEED_MIN);
    acc[k] = SERVO_ACC;
    g_q_written[k] = q[k];
  }
  g_bus.sync_write_pos(g_ids, JOINTS, pos, spd, acc);
}

void set_torque(bool on, uint32_t now, const double* q) {
  if (on) write_goals(q);  // goals = the current command (tracks the measured pose while limp)
  g_bus.torque_all(on);
  g_torque = on;
  g_torque_sent_ms = now;
}

// Pack voltage: the ADC divider, else the median servo reading (bench without a divider).
float pack_mv(uint32_t now) {
  const float adc = comms::vbat_mv();
  if (adc >= VBAT_PRESENT_MV) return adc;
  uint8_t v[JOINTS];
  int n = 0;
  for (int k = 0; k < JOINTS; ++k)
    if ((int32_t)(now - g_fb_ms[k]) < 2000 && g_fb_ms[k] != 0) v[n++] = g_volt_dv[k];
  if (n == 0) return 99999.0f;  // nothing sensed: never flag low battery on a USB-only bench
  for (int i = 1; i < n; ++i)
    for (int j = i; j > 0 && v[j - 1] > v[j]; --j) { uint8_t t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
  return v[n / 2] * 100.0f;
}

void check_servos(uint32_t now) {
  if (!g_torque) return;
  for (int k = 0; k < JOINTS; ++k) {
    if (!g_present[k] && CRAB_ALLOW_MISSING_SERVOS) continue;
    if ((int32_t)(now - g_fb_ms[k]) > SERVO_LOST_MS) {
      SupLock l;
      g_sup.servo_fault(g_lost_msg[k]);
      return;
    }
    if (g_temp_c[k] > SERVO_MAX_TEMP_C) {
      SupLock l;
      g_sup.servo_fault(g_hot_msg[k]);
      return;
    }
  }
}

}  // namespace

uint8_t control_begin() {
  uint8_t faults = 0;
  // IMU
  g_imu.set_orientation(CRAB_IMU_ORIENT);
  float bias[3];
  const bool have_bias = imu_bias_load(CRAB_NVS_PREFIX, bias);
  if (have_bias) g_imu.set_bias(bias);
  if (!g_imu.begin(PIN_SDA, PIN_SCL, CRAB_IMU_ADDR)) {
    faults |= fwp1::F_IMU;
    log_post(fwp1::LOG_ERROR, "MPU-6050 not found at 0x%02X (WHO_AM_I=0x%02X)", CRAB_IMU_ADDR, g_imu.who_am_i());
  } else {
    log_post(fwp1::LOG_INFO, "MPU-6050 ok (WHO_AM_I=0x%02X)%s", g_imu.who_am_i(),
             have_bias ? "" : ", no stored gyro bias: run CALIBRATE_IMU");
  }
  // Servo bus: ids leg*3 + joint + 1, all limp, ping, first feedback
  const int dirs[3] = {CRAB_DIR_COXA, CRAB_DIR_FEMUR, CRAB_DIR_TIBIA};
  static const char* jn[3] = {"coxa", "femur", "tibia"};
  for (int k = 0; k < JOINTS; ++k) {
    g_ids[k] = (uint8_t)(k + 1);
    g_dir[k] = dirs[k % 3] < 0 ? -1 : 1;
    snprintf(g_lost_msg[k], sizeof g_lost_msg[k], "servo %d (leg%d %s) lost: sitting down", k + 1, k / 3, jn[k % 3]);
    snprintf(g_hot_msg[k], sizeof g_hot_msg[k], "servo %d (leg%d %s) > %d C", k + 1, k / 3, jn[k % 3], SERVO_MAX_TEMP_C);
  }
  // until feedback arrives, assume the sitting pose (CrabSim.reset)
  Vec3 sit[LEGS];
  g_kin.neutral(STAND_FOOT_RADIUS_M, SIT_HEIGHT_M, sit);
  g_kin.ik_all(sit, g_q_meas);
  g_port.begin(PIN_SERVO_RX, PIN_SERVO_TX, SERVO_BAUD);
  g_bus.torque_all(false);
  int found = 0;
  char missing[80] = "";
  const uint32_t now = millis();
  for (int k = 0; k < JOINTS; ++k) {
    g_present[k] = g_bus.ping(g_ids[k]);
    sts::Feedback f;
    if (g_present[k] && g_bus.read_feedback(g_ids[k], &f)) apply_feedback(k, f, now);
    if (g_present[k]) {
      ++found;
    } else {
      const size_t l = strlen(missing);
      snprintf(missing + l, sizeof missing - l, "%s%d", l ? "," : "", g_ids[k]);
    }
  }
  memcpy(g_q_written, g_q_meas, sizeof g_q_written);
  g_motion.begin(g_q_meas);
  if (found == JOINTS) {
    log_post(fwp1::LOG_INFO, "servo bus: 18/18 STS3215 answered at %d baud", SERVO_BAUD);
  } else {
    log_post(fwp1::LOG_ERROR, "servo bus: %d/18 answered, missing ids %s", found, missing);
    if (!CRAB_ALLOW_MISSING_SERVOS) faults |= fwp1::F_MOTOR;
  }
  return faults;
}

bool control_save_bias() { return imu_bias_save(CRAB_NVS_PREFIX, g_new_bias); }

void control_emergency_torque_off() { g_bus.torque_all(false); }

void control_task(void*) {
  const bool wdt = esp_task_wdt_add(nullptr) == ESP_OK;
  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / CRAB_CONTROL_HZ);
  int64_t prev_us = esp_timer_get_time();
  uint32_t tick = 0;
  int imu_fail = 0;
  uint8_t prev_state = S_IDLE;
  Odometry odo;
  imu_math::Body body = {0, 0, 1, 0, 0, 0};

  for (;;) {
    vTaskDelayUntil(&last_wake, period);
    const int64_t t_us = esp_timer_get_time();
    const uint32_t loop_us = (uint32_t)(t_us - prev_us);
    prev_us = t_us;
    const uint32_t now = (uint32_t)(t_us / 1000);
    ++tick;

    // 1. IMU + tilt filter
    const bool imu_ok = g_imu.read(&body);
    if (imu_ok) {
      g_filter.update(body, COMP_ALPHA, (float)DT);
      imu_fail = 0;
    } else {
      ++imu_fail;
    }
    const float pitch = g_filter.pitch_deg(), roll = g_filter.roll_deg();
    const float yaw_rate = imu_ok ? body.gz : 0.0f;

    // 2. Supervisor
    const float vbat = pack_mv(now);
    const SupConfig sc = sup_cfg();
    uint8_t state, faults, owner;
    double cmd[3];
    Request req;
    uint8_t sk_id = 0, sk_act = 0;
    int16_t sk_arg = 0;
    bool sk_req;
    uint8_t mv_id = 0, mv_act = 0;
    int16_t mv_arg = 0;
    bool mv_req, drive_moving;
    {
      SupLock l;
      if (imu_fail >= IMU_LOST_TICKS) g_sup.fault_stop(F_IMU, "IMU lost: sitting down");
      g_sup.tick(now, DT, roll, pitch, vbat, sc);
      req = g_sup.take_request();
      state = g_sup.state();
      faults = g_sup.faults();
      owner = g_sup.owner();
      memcpy(cmd, g_sup.cmd(), sizeof cmd);
      sk_req = g_sup.take_skill_request(&sk_id, &sk_act, &sk_arg);
      mv_req = g_sup.take_move_request(&mv_id, &mv_act, &mv_arg);
      drive_moving = g_sup.drive_moving();
    }

    // 3. Gyro calibration during CALIBRATING (servos are limp: disarm is required)
    if (state == S_CALIBRATING) {
      if (prev_state != S_CALIBRATING) {
        g_cal_n = 0;
        for (int i = 0; i < 3; ++i) { g_cal_sum[i] = 0; g_cal_min[i] = 1e9f; g_cal_max[i] = -1e9f; }
      }
      float raw[3];
      if (g_imu.read_raw_gyro(raw)) {
        for (int i = 0; i < 3; ++i) {
          g_cal_sum[i] += raw[i];
          if (raw[i] < g_cal_min[i]) g_cal_min[i] = raw[i];
          if (raw[i] > g_cal_max[i]) g_cal_max[i] = raw[i];
        }
        ++g_cal_n;
      }
    } else if (prev_state == S_CALIBRATING) {
      bool ok = g_cal_n >= IMU_CAL_MIN_SAMPLES;
      for (int i = 0; i < 3 && ok; ++i) ok = (g_cal_max[i] - g_cal_min[i]) < IMU_CAL_MAX_SPREAD_DPS;
      if (ok) {
        for (int i = 0; i < 3; ++i) g_new_bias[i] = (float)(g_cal_sum[i] / g_cal_n);
        g_imu.set_bias(g_new_bias);
        g_filter.invalidate();
        g_calib_save_pending = true;
      } else {
        log_post(fwp1::LOG_ERROR, "IMU calibration failed (%d samples or the robot moved)", g_cal_n);
      }
      SupLock l;
      g_sup.imu_ok(ok);
    }
    prev_state = state;

    // 3b. Setup skills (robot disarmed; leaving IDLE aborts them and releases a held zero pose)
    SkillIn sin;
    sin.now_ms = now;
    sin.imu = {pitch, roll, body.gx, body.gy, body.gz,
               sqrtf(body.ax * body.ax + body.ay * body.ay + body.az * body.az), imu_ok};
    sin.q_meas = g_q_meas;
    sin.motion = g_motion.mode();
    sin.reachable = g_motion.reachable();
    if (sk_req) {
      if (sk_act) g_skills.start(sk_id, sk_arg, sin);
      else if (g_skills.id() == sk_id) g_skills.stop("stopped");
    }
    if ((g_skills.active() || g_skills.holding()) && state != S_IDLE) g_skills.stop("aborted: the robot left IDLE");
    SkillOut sout;
    g_skills.tick(sin, g_reader, &sout);
    if (!g_skills.active()) {
      SupLock l;
      g_sup.skill_finished();
    }
    {
      setup_skills::Line ln;
      if (g_skills.pop_line(&ln)) log_post(ln.level, "%s", ln.text);
    }

    // 4. Motion layer -> 18 joint goals
    const int gp = (int)lroundf(P(crab_params::GAIT));
    if (req == REQ_NONE) req = sout.request;  // supervisor requests win over a skill's
    if (req != REQ_NONE) g_motion.request(req, g_q_meas, gp);
    // 4a. Crab moves (SKILL 32-51; crab_moves.h): start / stop, a DRIVE that moves cancels the move
    g_motion.set_max_turn(sc.max_turn_mrad_s);
    if (mv_req) {
      if (mv_act) g_motion.start_move(mv_id, mv_arg);
      else if (g_motion.moves().id() == mv_id) g_motion.stop_move("stopped");
    }
    if (req == REQ_NONE && drive_moving && g_motion.moves().busy()) g_motion.stop_move("drive command");
    const bool stood = g_motion.step(DT, gait_cfg(), gp, cmd, pitch * (M_PI / 180.0), roll * (M_PI / 180.0), g_q_meas);
    if (stood) {
      SupLock l;
      g_sup.stood_up();
    }
    {
      char ev[moves::MoveRunner::EVENT_LEN];
      while (g_motion.moves().pop_event(ev)) log_post(fwp1::LOG_INFO, "%s", ev);
    }

    // 5. Servo bus (a setup skill holding the joints overrides the limp motion layer)
    const double* goals = sout.hold_joints ? sout.q : g_motion.q_cmd();
    const bool want = g_motion.torque() || sout.hold_joints;
    if (want != g_torque) {
      set_torque(want, now, goals);
    } else if ((int32_t)(now - g_torque_sent_ms) > SERVO_TORQUE_REFRESH_MS) {
      g_bus.torque_all(want);
      g_torque_sent_ms = now;
    }
    if (g_torque && (tick % SERVO_WRITE_DIV) == 0) write_goals(goals);
    if ((tick % 10) == 1 || (tick % 10) == 6) read_feedback(now);  // 20 Hz, never on a write tick
    check_servos(now);

    // 6. Odometry (realised gait twist, gyro heading) and side speeds for STATE
    double tw[3];
    g_motion.twist(tw);
    odo.update(DT, tw, yaw_rate);
    const double half_track = g_gait.foot_radius() * 1000.0;  // mm

    // 7. Publish
    Telemetry t;
    t.t_ms = now;
    t.pitch_deg = pitch;
    t.roll_deg = roll;
    t.pitch_rate_dps = imu_ok ? body.gy : 0.0f;
    t.yaw_rate_dps = yaw_rate;
    t.ax = body.ax; t.ay = body.ay; t.az = body.az;
    t.gx = body.gx; t.gy = body.gy; t.gz = body.gz;
    t.accel_trust = g_filter.accel_trust_last();
    t.v_left = (float)(tw[0] * 1000.0 - tw[2] * half_track);
    t.v_right = (float)(tw[0] * 1000.0 + tw[2] * half_track);
    t.x_mm = (float)odo.x_mm;
    t.y_mm = (float)odo.y_mm;
    t.heading_deg = (float)odo.heading_deg;
    t.vbat_mv = vbat > 60000.0f ? 0.0f : vbat;
    t.state = state;
    t.faults = faults;
    t.owner = owner;
    t.cmd_v = (float)cmd[0];
    t.cmd_w = (float)cmd[2];
    t.loop_us = loop_us;
    t.tick = tick;
    t.torque = g_torque;
    t.walking = g_motion.walking();
    t.skill_id = g_motion.moves().id() ? g_motion.moves().id() : g_skills.id();
    t.skill_ms = g_motion.moves().id() ? (uint32_t)(g_motion.moves().t() * 1000.0) : g_skills.elapsed_ms(now);
    for (int k = 0; k < JOINTS; ++k) t.joints[k] = (float)g_q_meas[k];
    telemetry_publish(t);

    if (wdt) esp_task_wdt_reset();
  }
}
