// Mirrors protocol/PROTOCOL.md (param table) and robots/flamy/robot.yaml.
// Used for grouping/units always, and as the full data source in demo mode.

export const PARAMS = [
  // id, name, default, min, max, unit, group, label, step
  [1, 'kp_pitch', 1.4066, 0, 5, '(m/s²)/°', 'balance', 'Pitch Kp', 0.005],
  [2, 'ki_pitch', 0.0, 0, 5, '', 'balance', 'Pitch Ki', 0.005],
  [3, 'kd_pitch', 0.0558, 0, 1, 'per °/s', 'balance', 'Pitch Kd', 0.001],
  [8, 'pitch_trim_deg', 0.0, -10, 10, '°', 'balance', 'Pitch trim', 0.05],
  [4, 'kp_speed', 0.0183, 0, 1, '° per mm/s', 'speed', 'Speed Kp', 0.001],
  [5, 'ki_speed', 0.0014, 0, 1, '', 'speed', 'Speed Ki', 0.0005],
  [9, 'max_tilt_deg', 8.0, 1, 20, '°', 'speed', 'Max lean', 0.1],
  [6, 'k_yaw', 1.0, 0, 5, '', 'yaw', 'Yaw feed-forward', 0.01],
  [7, 'kp_yaw', 0.19, 0, 1, '', 'yaw', 'Yaw-rate Kp', 0.01],
  [23, 'max_turn_mrad_s', 3000, 100, 10000, 'mrad/s', 'yaw', 'Max turn rate', 10],
  [10, 'fall_angle_deg', 40.0, 15, 180, '°', 'limits', 'Fall angle', 0.5],
  [11, 'max_speed_mm_s', 900, 50, 2000, 'mm/s', 'limits', 'Max speed', 10],
  [12, 'max_accel_mm_s2', 1500, 100, 10000, 'mm/s²', 'limits', 'Max accel', 10],
  [13, 'cmd_timeout_ms', 500, 100, 5000, 'ms', 'limits', 'Command timeout', 10],
  [19, 'vbat_low_mv', 10500, 3000, 30000, 'mV', 'limits', 'Low battery', 50],
  [15, 'wheel_diameter_mm', 90, 30, 300, 'mm', 'hardware', 'Wheel diameter', 0.5],
  [16, 'track_mm', 176, 50, 500, 'mm', 'hardware', 'Track width', 0.5],
  [17, 'steps_per_rev', 3200, 200, 51200, 'steps', 'hardware', 'Steps / rev', 1],
  [18, 'vbat_scale', 4.03, 1, 20, '×', 'hardware', 'Battery divider', 0.01],
  [21, 'invert_left', 0, 0, 1, '', 'hardware', 'Invert left', 1],
  [22, 'invert_right', 1, 0, 1, '', 'hardware', 'Invert right', 1],
  [24, 'kp_motor_dc', 0.8, 0, 10, '', 'hardware', 'DC motor gain', 0.01],
  [25, 'deadband_dc', 0.06, 0, 0.9, 'duty', 'hardware', 'DC motor start duty', 0.01],
  [14, 'comp_alpha', 0.9938, 0.5, 0.999, '', 'filters', 'Gyro weight α', 0.001],
  [20, 'telem_hz', 50, 5, 100, 'Hz', 'filters', 'Telemetry rate', 1],
  // kickstand + get-up (docs/FLAMY_SKILLS_PLAN.md §3.2)
  [26, 'stand_rest_deg', 45, 1, 60, '°', 'stand', 'Rest angle (from ground)', 1],
  [27, 'stand_auto', 1, 0, 1, '', 'stand', 'Catch falls with the stand', 1],
  [28, 'getup_enable', 1, 0, 1, '', 'stand', 'Get up on arm', 1],
  [29, 'stand_speed_dps', 180, 10, 600, '°/s', 'stand', 'Stand servo speed', 5],
  [30, 'getup_max_tries', 3, 1, 10, '', 'stand', 'Get-up tries', 1],
  [31, 'stand_trim_deg', 0, -10, 10, '°', 'stand', 'Stand trim', 0.1],
  // front kickstand (PROTOCOL.md params 32-34)
  [32, 'front_stand_enable', 1, 0, 1, '', 'stand', 'Front stand fitted', 1],
  [33, 'front_rest_deg', 50, 30, 60, '°', 'stand', 'Front rest angle (from ground)', 1],
  [34, 'front_stand_trim_deg', 0, -20, 20, '°', 'stand', 'Front stand trim', 0.1],
  // neck: the phone head (PROTOCOL.md params 35-37). Targets, not tunings: the Live page's Head tab sets them
  [35, 'neck_pan_deg', 0, -90, 90, '°', 'neck', 'Head pan (+ left)', 1],
  [36, 'neck_tilt_deg', 0, -30, 60, '°', 'neck', 'Head tilt (+ up)', 1],
  [37, 'neck_speed_dps', 180, 10, 600, '°/s', 'neck', 'Head speed', 5],
  [38, 'bal_mode', 0, 0, 1, '', 'balance', 'Direct balance law (TT DC)', 1],
  [39, 'bal_kp', 0.08, 0, 1, 'duty/°', 'balance', 'Direct Kp', 0.005],
  [40, 'bal_ki', 0.5, 0, 5, 'duty/°·s', 'balance', 'Direct Ki', 0.01],
  [41, 'bal_kd', 0.0025, 0, 0.1, 'duty per °/s', 'balance', 'Direct Kd', 0.0005],
  [42, 'imu_cal', 0, 0, 2, '', 'filters', 'IMU mounting command', 1],
  [43, 'dc_pulse_band', 0, 0, 0.5, '', 'balance', 'Small commands as pulses (0 = off)', 0.01],
  [44, 'k_accel_lean', 0, 0, 0.1, '° per mm/s²', 'speed', 'Lean for take-off and stop (0 = off)', 0.001],
].map(([id, name, def, min, max, unit, group, label, step]) => ({ id, name, default: def, min, max, unit, group, label, step }));

export const PARAM_BY_NAME = Object.fromEntries(PARAMS.map(p => [p.name, p]));
export const PARAM_BY_ID = Object.fromEntries(PARAMS.map(p => [p.id, p]));

export const GROUPS = [
  { id: 'balance', name: 'Balance', note: 'Pitch PD loop, 200 Hz. Leans the wheels under the body.' },
  { id: 'speed', name: 'Speed loop', note: 'PI on wheel speed, 50 Hz. Sets the lean that produces motion.' },
  { id: 'yaw', name: 'Yaw', note: 'Differential wheel speed for turning.' },
  { id: 'limits', name: 'Limits', note: 'Safety envelope enforced by firmware.' },
  { id: 'hardware', name: 'Hardware', note: 'Geometry and drive configuration.' },
  { id: 'filters', name: 'Filters', note: 'IMU fusion and telemetry.' },
  { id: 'stand', name: 'Stand & get-up', note: 'Rear kickstand servo: catches falls, holds the rest angle, pushes Flamy back up.' },
  { id: 'neck', name: 'Neck', note: 'Phone head: pan and tilt targets and how fast the servos move. The head goes straight while the robot is down.' },
];

export const STATES = ['boot', 'idle', 'armed_wait', 'balancing', 'fallen', 'estop', 'wheels_test', 'calibrating', 'active', 'getting_up', 'resting', 'lowering'];
export const STATE_UI = {
  boot: { label: 'Booting', tone: '' },
  idle: { label: 'Idle', tone: '' },
  armed_wait: { label: 'Armed, waiting upright', tone: 'warn' },
  balancing: { label: 'Balancing', tone: 'ok' },
  fallen: { label: 'Fallen', tone: 'danger' },
  estop: { label: 'E-stopped', tone: 'danger' },
  wheels_test: { label: 'Wheels test', tone: 'warn' },
  calibrating: { label: 'Calibrating IMU', tone: 'warn' },
  active: { label: 'Active', tone: 'ok' },  // armed and moving (rover, crab)
  getting_up: { label: 'Getting up', tone: 'warn' },
  resting: { label: 'Resting on stand', tone: '' },
  lowering: { label: 'Lowering', tone: 'warn' },
};
/** States in which the motors are live (top bar, Overview, palette). */
export const ARMED_STATES = ['balancing', 'armed_wait', 'wheels_test', 'active', 'calibrating', 'getting_up'];

export const FLAMY = {
  id: 'flamy', name: 'Flamy', kind: 'two_wheel_balancer', version: '0.1.0', status: 'active',
  tagline: 'Two-wheeled self-balancer with an iPhone 13 for a face.',
  drive: { interface: 'diff_balance', max_speed_m_s: 0.6, max_turn_rad_s: 3.0 },
  capabilities: ['drive', 'balance', 'imu', 'battery', 'phone_brain', 'camera_via_phone', 'speech_via_phone', 'face_display'],
  physical: { wheel_diameter: 90, wheel_width: 22, track: 176, body_width: 120, body_depth: 70, height_to_phone_top: 330, phone_mount_height: 260, axle_height: 45 },
  components: {
    motors: { type: 'NEMA17 42x42x40 1.8deg', count: 2, mass: 280 },
    drivers: { type: 'A4988 / MP6500 / DRV8825 STEP-DIR', count: 2, microstep: 16 },
    alt_motors: { type: 'JGB37-520 12V DC + Hall encoder (DRV8833/TB6612)', mass: 95 },
    imu: { type: 'MPU-6050 (GY-521)', i2c_addr: '0x68', mount: 'on axle plane, x forward, z up' },
    mcu: { type: 'ESP32 DevKit V1 (WROOM-32) | ESP32-S3-DevKitC-1 N16R8', mass: 10 },
    battery: { type: '3S Li-ion 18650 pack 11.1V 2600mAh', mass: 150 },
    regulator: { type: 'LM2596/MP1584 buck 12V->5V 3A', mass: 12 },
    phone: { type: 'iPhone 13', dims_mm: [146.7, 71.5, 7.65], mass: 174 },
    wheels: { type: '90mm PLA hub + TPU tire / rubber o-ring', mass: 45 },
  },
  firmware: {
    boards: {
      esp32: { pio_env: 'esp32dev', i2c_sda: 21, i2c_scl: 22, step_l: 25, dir_l: 26, step_r: 32, dir_r: 33, en: 27, vbat_adc: 34, led: 2, dc: { l_in1: 25, l_in2: 26, r_in1: 32, r_in2: 33, enc_la: 18, enc_lb: 19, enc_ra: 16, enc_rb: 17 } },
      esp32s3: { pio_env: 'esp32s3', i2c_sda: 8, i2c_scl: 9, step_l: 4, dir_l: 5, step_r: 6, dir_r: 7, en: 15, vbat_adc: 1, led: 48, dc: { l_in1: 4, l_in2: 5, r_in1: 6, r_in2: 7, enc_la: 10, enc_lb: 11, enc_ra: 12, enc_rb: 13 } },
      esp32c3: { pio_env: 'esp32c3', i2c_sda: 8, i2c_scl: 9, step_l: 4, dir_l: 5, step_r: 6, dir_r: 7, en: 10, vbat_adc: 0, led: -1, experimental: true },
      esp32s2: { pio_env: 'esp32s2', i2c_sda: 8, i2c_scl: 9, step_l: 4, dir_l: 5, step_r: 6, dir_r: 7, en: 15, vbat_adc: 1, led: 15, note: 'no Bluetooth — Wi-Fi only' },
    },
    vbat_divider: { r_top_k: 30, r_bottom_k: 10 },
    control_hz: 200,
  },
};

export const PLANNED = [
  { id: 'rover', name: 'Mars Rover', kind: 'rocker_bogie_rover', status: 'planned', tagline: 'Six-wheel rocker-bogie chassis. Same Studio, same phone brain.', capabilities: ['drive', 'imu', 'battery', 'phone_brain'] },
  { id: 'crab', name: 'Robotic Crab', kind: 'hexapod_crab', status: 'planned', tagline: 'Six-legged walker with sideways gait.', capabilities: ['walk', 'imu', 'battery'] },
];

export const BOARD_LABELS = { esp32: 'ESP32', esp32s3: 'ESP32-S3', esp32c3: 'ESP32-C3', esp32s2: 'ESP32-S2' };

export const PIN_LABELS = {
  i2c_sda: ['I²C SDA', 'MPU-6050 SDA'], i2c_scl: ['I²C SCL', 'MPU-6050 SCL'],
  step_l: ['STEP left', 'Driver L · STEP'], dir_l: ['DIR left', 'Driver L · DIR'],
  step_r: ['STEP right', 'Driver R · STEP'], dir_r: ['DIR right', 'Driver R · DIR'],
  en: ['Enable', 'Both drivers · EN (active low)'], vbat_adc: ['Battery sense', '30k / 10k divider'],
  led: ['Status LED', 'Onboard LED'],
  l_in1: ['Left IN1', 'H-bridge'], l_in2: ['Left IN2', 'H-bridge'], r_in1: ['Right IN1', 'H-bridge'], r_in2: ['Right IN2', 'H-bridge'],
  enc_la: ['Encoder L · A', 'Hall'], enc_lb: ['Encoder L · B', 'Hall'], enc_ra: ['Encoder R · A', 'Hall'], enc_rb: ['Encoder R · B', 'Hall'],
};

export const DOCS = [
  { title: 'Wire protocol (FWP1)', path: 'protocol/PROTOCOL.md' },
  { title: 'Studio API', path: 'protocol/STUDIO_API.md' },
  { title: 'Wiring', path: 'docs/WIRING.md' },
  { title: 'Assembly', path: 'docs/ASSEMBLY.md' },
  { title: 'Bring-up', path: 'docs/BRINGUP.md' },
  { title: 'Robot manifest', path: 'robots/flamy/robot.yaml' },
];
