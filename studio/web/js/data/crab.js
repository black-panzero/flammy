// Mirrors robots/crab/robot.yaml (+ cad/build_crab.py joint conventions). The server's `hello`
// manifest wins; this copy keeps demo mode and first paint honest.

export const CRAB = {
  id: 'crab', name: 'Crab', kind: 'radial_hexapod', version: '0.1.0', status: 'sim',
  tagline: 'Round-bodied hexapod. Six radial legs, walks sideways as easily as forward.',
  drive: { interface: 'holonomic', max_speed_m_s: 0.15, max_turn_rad_s: 0.8 },
  capabilities: ['walk', 'strafe', 'imu', 'battery', 'body_pose', 'phone_brain', 'camera_via_phone', 'speech_via_phone', 'face_display'],
  layout: { legs: 6, arrangement: 'radial', leg_angles_deg: [30, 90, 150, 210, 270, 330], dof_per_leg: 3, gaits: ['tripod', 'ripple', 'wave'] },
  physical: { body_diameter: 170, body_height: 55, coxa_length: 45, femur_length: 80, tibia_length: 120, stretched_diameter: 660, standing_height: 110 },
  components: {
    servos: { type: 'Feetech STS3215 serial bus servo, 12 V 30 kg cm variant (ST-3215-C018)', count: 18, mass: 55 },
    bus: { type: 'Waveshare/Feetech bus servo adapter (half-duplex UART)', count: 1 },
    mcu: { type: 'ESP32-S3-DevKitC-1 N16R8' },
    imu: { type: 'MPU-6050' },
    battery: { type: '3S Li-ion 18650 11.1V 3000mAh', mass: 150 },
    regulator: { type: 'MP1584 buck 12V->5V 3A (logic only; servos on battery)' },
    phone: { type: 'iPhone 13', mass: 174 },
  },
  joints: [0, 1, 2, 3, 4, 5].flatMap(i => [`leg${i}_coxa`, `leg${i}_femur`, `leg${i}_tibia`]),
  params: [
    { id: 32, name: 'gait', default: 0, min: 0, max: 2, unit: '', note: '0 tripod, 1 ripple, 2 wave' },
    { id: 33, name: 'step_height_mm', default: 35, min: 10, max: 70, unit: 'mm' },
    { id: 34, name: 'stride_mm', default: 60, min: 10, max: 110, unit: 'mm' },
    { id: 35, name: 'body_height_mm', default: 110, min: 60, max: 160, unit: 'mm' },
    { id: 36, name: 'cycle_s', default: 0.9, min: 0.4, max: 3.0, unit: 's' },
    { id: 37, name: 'max_speed_mm_s', default: 150, min: 20, max: 300, unit: 'mm/s' },
    { id: 38, name: 'max_turn_mrad_s', default: 800, min: 100, max: 2000, unit: 'mrad/s' },
    { id: 39, name: 'cmd_timeout_ms', default: 500, min: 100, max: 5000, unit: 'ms' },
  ],
  firmware: {
    status: 'planned',
    boards: { esp32s3: { pio_env: 'crab_esp32s3', i2c_sda: 8, i2c_scl: 9, servo_uart_tx: 17, servo_uart_rx: 18, servo_baud: 1000000, vbat_adc: 1, led: 48 } },
    servo_ids: 'leg*3 + joint + 1  (1..18)',
  },
  sim: { module: 'perceptx_studio.sims.crab', class: 'CrabSim', mjcf: 'robots/crab/mjcf/scene.xml' },
};

// Leg conventions (robots/crab/cad/build_crab.py): coxa yaw about +z, 0 = radially out, + = CCW from
// above; femur + lifts the thigh; tibia + folds the shank down, relative to the femur. All 0 = flat.
export const CRAB_GEOM = { r_coxa: 70, femur_dz: -16.5 };

export const GAITS = [['tripod', 'Tripod'], ['ripple', 'Ripple'], ['wave', 'Wave']];

export const CRAB_PARAM_UI = {
  gait: ['gait', 'Gait', 1],
  cycle_s: ['gait', 'Cycle time', 0.05],
  stride_mm: ['gait', 'Stride', 1],
  step_height_mm: ['gait', 'Step height', 1],
  body_height_mm: ['pose', 'Body height', 1],
  max_speed_mm_s: ['limits', 'Max speed', 5],
  max_turn_mrad_s: ['limits', 'Max turn rate', 10],
  cmd_timeout_ms: ['limits', 'Command timeout', 10],
};
export const CRAB_GROUPS = [
  { id: 'gait', name: 'Gait', note: 'Tripod is fastest; ripple and wave keep more feet down.' },
  { id: 'pose', name: 'Body pose', note: 'Standing height of the body above the floor.' },
  { id: 'limits', name: 'Limits', note: 'Safety envelope enforced by firmware.' },
];

/** Forward kinematics of one leg (mm, body frame, top-down x/y + height z). */
export function crabLegFK(phys, legAngleDeg, coxa, femur, tibia) {
  const rc = phys.r_coxa ?? CRAB_GEOM.r_coxa, dz = phys.femur_dz ?? CRAB_GEOM.femur_dz;
  const C = phys.coxa_length, F = phys.femur_length, T = phys.tibia_length;
  const a = legAngleDeg * Math.PI / 180, yaw = a + coxa;
  const hip = [rc * Math.cos(a), rc * Math.sin(a)];
  const rKnee = C + F * Math.cos(femur), zKnee = dz + F * Math.sin(femur);
  const rFoot = rKnee + T * Math.cos(femur - tibia), zFoot = zKnee + T * Math.sin(femur - tibia);
  const at = (r) => [hip[0] + r * Math.cos(yaw), hip[1] + r * Math.sin(yaw)];
  return { hip, femurJoint: at(C), knee: at(rKnee), foot: at(rFoot), zKnee, zFoot };
}

/** Inverse of crabLegFK for a foot at (x, y, z) in the body frame (used by the demo toy). */
export function crabLegIK(phys, legAngleDeg, x, y, z) {
  const rc = phys.r_coxa ?? CRAB_GEOM.r_coxa, dz = phys.femur_dz ?? CRAB_GEOM.femur_dz;
  const C = phys.coxa_length, F = phys.femur_length, T = phys.tibia_length;
  const a = legAngleDeg * Math.PI / 180;
  const hx = x - rc * Math.cos(a), hy = y - rc * Math.sin(a);
  let coxa = Math.atan2(hy, hx) - a; coxa = Math.atan2(Math.sin(coxa), Math.cos(coxa));
  const r = Math.hypot(hx, hy) - C, h = z - dz;
  const d = Math.min(F + T - 1e-3, Math.hypot(r, h));
  const cosK = (F * F + T * T - d * d) / (2 * F * T);
  const knee = Math.PI - Math.acos(Math.max(-1, Math.min(1, cosK)));  // bend between femur and tibia
  const femur = Math.atan2(h, r) + Math.acos(Math.max(-1, Math.min(1, (F * F + d * d - T * T) / (2 * F * d))));
  return [coxa, femur, knee];
}
