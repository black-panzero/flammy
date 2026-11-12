// Mirrors robots/rover/robot.yaml (+ cad/rover_geometry.py for the schematic). The server's `hello`
// manifest wins; this copy keeps demo mode and first paint honest.

export const ROVER = {
  id: 'rover', name: 'Rover', kind: 'double_bogie_rover', version: '0.1.0', status: 'sim',
  tagline: 'Sixteen wheels on double inverted-V bogies. Skid steer, every wheel on the ground.',
  drive: { interface: 'skid_steer', max_speed_m_s: 0.35, max_turn_rad_s: 1.5 },
  capabilities: ['drive', 'imu', 'battery', 'terrain_adaptive', 'phone_brain', 'camera_via_phone', 'speech_via_phone', 'face_display'],
  suspension: { bogies_per_side: 2, legs_per_bogie: 2, wheels_per_pair: 2, pair_layout: 'dual', total_wheels: 16, differential: false },
  physical: { wheel_diameter: 56, wheel_width: 22, body_length: 380, body_width: 180, body_height: 70, track: 278, ground_clearance: 70, bogie_spacing: 276, leg_span: 140 },
  components: {
    drive_motors: { type: 'TT gear motor 1:120, dual shaft', count: 8, mass: 30.6 },
    drivers: { type: 'TB6612FNG dual H-bridge', count: 2, note: '4 channels: FL, RL, FR, RR bogies; 4 motors wired in parallel per channel' },
    mcu: { type: 'ESP32-S3-DevKitC-1 N16R8' },
    imu: { type: 'MPU-6050' },
    battery: { type: '2S Li-ion 18650 7.4V 3000mAh', mass: 95 },
    regulator: { type: 'MP1584 buck 7.4V->5V 3A' },
    phone: { type: 'iPhone 13', mass: 174 },
  },
  joints: [
    'left_front_bogie', 'left_rear_bogie', 'right_front_bogie', 'right_rear_bogie',
    'left_front_bogie_front_pair', 'left_front_bogie_rear_pair', 'left_rear_bogie_front_pair', 'left_rear_bogie_rear_pair',
    'right_front_bogie_front_pair', 'right_front_bogie_rear_pair', 'right_rear_bogie_front_pair', 'right_rear_bogie_rear_pair',
  ],
  params: [
    { id: 32, name: 'max_speed_mm_s', default: 350, min: 50, max: 600, unit: 'mm/s' },
    { id: 33, name: 'max_turn_mrad_s', default: 700, min: 100, max: 4000, unit: 'mrad/s' },
    { id: 34, name: 'max_accel_mm_s2', default: 600, min: 100, max: 3000, unit: 'mm/s²' },
    { id: 35, name: 'cmd_timeout_ms', default: 500, min: 100, max: 5000, unit: 'ms' },
    { id: 36, name: 'turn_slip_gain', default: 1.6, min: 1.0, max: 3.0, unit: '', note: 'skid-steer slip compensation' },
    { id: 37, name: 'fall_angle_deg', default: 50, min: 20, max: 80, unit: 'deg' },
  ],
  firmware: {
    status: 'planned',
    boards: { esp32s3: { pio_env: 'rover_esp32s3', i2c_sda: 8, i2c_scl: 9, fl_in1: 4, fl_in2: 5, rl_in1: 6, rl_in2: 7, fr_in1: 15, fr_in2: 16, rr_in1: 17, rr_in2: 18, stby: 10, vbat_adc: 1, led: 48 } },
  },
  sim: { module: 'perceptx_studio.sims.rover', class: 'RoverSim', mjcf: 'robots/rover/mjcf/scene.xml' },
};

// Side-view geometry (mm), from robots/rover/cad/rover_geometry.py. Base frame: x forward, z up,
// origin at the bogie pivots. Bogie joints: + = nose up (axis -y). Each leg end carries a DUAL wheel
// carrier (two tyres side by side on one axle, lorry style) whose `*_pair` joint is a passive roll
// pivot (axis +x, + = left tyre up). pair_pitch is only used if a manifest says pair_layout: tandem.
// The manifest (`physical`, `suspension.pair_layout`) wins where it has a value: see roverGeom().
export const ROVER_GEOM = {
  pair_layout: 'dual', wheel_d: 56, wheel_w: 22, dual_gap: 36, pair_pitch: 62, pair_pivot_h: 0,
  leg_span: 130, apex_h: 56, bogie_spacing: 260,
  body_l: 380, body_h: 70, body_z0: -14, mast_x: 150, mast_h: 62, track: 284,
};

/** ROVER_GEOM with the live manifest's numbers over it (server `hello` wins over the mirror). */
export function roverGeom(r) {
  const ph = r?.physical || {}, G = { ...ROVER_GEOM };
  const num = (v) => (Number.isFinite(+v) && v !== null && v !== '' ? +v : undefined);
  const set = (k, v) => { if (num(v) !== undefined) G[k] = num(v); };
  set('wheel_d', ph.wheel_diameter); set('wheel_w', ph.wheel_width); set('track', ph.track);
  set('bogie_spacing', ph.bogie_spacing); set('leg_span', ph.leg_span); set('body_l', ph.body_length);
  set('body_h', ph.body_height); set('dual_gap', ph.dual_gap); set('pair_pitch', ph.pair_pitch);
  set('pair_pivot_h', ph.pair_pivot_h); set('apex_h', ph.apex_h);
  const lay = r?.suspension?.pair_layout;
  if (lay === 'dual' || lay === 'tandem') G.pair_layout = lay;
  return G;
}

export const ROVER_PARAM_UI = {
  max_speed_mm_s: ['limits', 'Max speed', 10],
  max_turn_mrad_s: ['limits', 'Max turn rate', 10],
  max_accel_mm_s2: ['limits', 'Max accel', 10],
  cmd_timeout_ms: ['limits', 'Command timeout', 10],
  fall_angle_deg: ['limits', 'Tip-over angle', 0.5],
  turn_slip_gain: ['drive', 'Turn slip gain', 0.05],
};
export const ROVER_GROUPS = [
  { id: 'drive', name: 'Skid steer', note: 'Inner wheels slip when turning; this gain makes up the lost yaw rate.' },
  { id: 'limits', name: 'Limits', note: 'Safety envelope enforced by firmware.' },
];

export const TERRAINS = [['flat', 'Flat'], ['rough', 'Rough'], ['rocks', 'Rocks'], ['ramp', 'Ramp']];
