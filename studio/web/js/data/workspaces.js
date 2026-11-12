// Workspace descriptors (protocol/WORKSPACE_CONTRACT.md) built on the client.
//   buildDescriptor(manifest, extra) turns a robot manifest (hello.robots entry or a built-in mirror)
//   into a WorkspaceDescriptor. Used by demo mode and as the fallback while a backend has not sent a
//   `workspace` message for a robot yet. A server descriptor always wins.
//   WORKSPACE_BLOCKS mirror the `workspace:` blocks in robots/*/robot.yaml for the built-in robots.

export const PAGE_IDS = ['overview', 'live', 'setup', 'firmware', 'tune', 'train', 'arena', 'missions', 'hardware', 'logs'];

const RENDERS = {
  flamy: ['flamy_front34.png', 'flamy_side.png', 'flamy_rear34.png', 'flamy_top.png', 'flamy_exploded.png'],
  rover: ['rover_front34.png', 'rover_side.png', 'rover_terrain.png', 'rover_rear34.png', 'rover_top.png'],
  crab: ['crab_front34.png', 'crab_crabwalk.png', 'crab_side.png', 'crab_top.png'],
};

export const WORKSPACE_BLOCKS = {
  flamy: {
    live: { instrument: 'ui/instrument.js', controls: ['drive', 'mode'] },
    setup: [
      { id: 'print', title: 'Print and assemble the body', doc: 'docs/ASSEMBLY.md' },
      { id: 'wire', title: 'Wire ESP32, drivers and MPU-6050', doc: 'docs/WIRING.md' },
      { id: 'vref', title: 'Set A4988 current limit (VREF)', doc: 'docs/WIRING.md' },
      { id: 'flash', title: 'Flash firmware', action: 'firmware.upload' },
      { id: 'imu', title: 'Calibrate the IMU (robot still)', action: 'mode.calibrate_imu' },
      { id: 'wheels', title: 'Wheels test on a stand', action: 'mode.wheels_test' },
      { id: 'com', title: 'Measure the real centre of mass', doc: 'docs/ASSEMBLY.md' },
      { id: 'balance', title: 'First balance (hand ready)', doc: 'docs/BRINGUP.md' },
      { id: 'phone', title: 'Dock the iPhone and pair', doc: 'docs/BRINGUP.md' },
    ],
    firmware: { project: 'firmware', envs: ['esp32dev', 'esp32dev_dc', 'esp32s3', 'esp32s3_dc', 'esp32c3', 'esp32s2'], default_env: 'esp32s3', monitor_baud: 115200 },
    tune: { groups: [
      { title: 'Balance', params: ['kp_pitch', 'ki_pitch', 'kd_pitch', 'pitch_trim_deg'] },
      { title: 'Speed loop', params: ['kp_speed', 'ki_speed', 'max_tilt_deg'] },
      { title: 'Turning', params: ['k_yaw', 'kp_yaw', 'max_turn_mrad_s'] },
      { title: 'Limits', params: ['fall_angle_deg', 'max_speed_mm_s', 'max_accel_mm_s2', 'cmd_timeout_ms'] },
      { title: 'Filters', params: ['comp_alpha'] },
      { title: 'Stand & get-up', params: ['stand_rest_deg', 'stand_auto', 'getup_enable', 'stand_speed_dps', 'getup_max_tries', 'stand_trim_deg'] },
      { title: 'Hardware', params: ['wheel_diameter_mm', 'track_mm', 'steps_per_rev', 'vbat_scale', 'vbat_low_mv', 'telem_hz', 'invert_left', 'invert_right', 'kp_motor_dc', 'deadband_dc'] },
    ] },
    missions: { skills: ['go_to', 'check_place', 'come_here', 'follow', 'turn_around', 'patrol'] },
    sim: { scenarios: ['flat_floor', 'randomized', 'heavy_phone', 'light_phone'], terrains: [] },
  },
  rover: {
    live: { instrument: 'ui/instrument.js', controls: ['drive', 'terrain'] },
    setup: [
      { id: 'print', title: 'Print body, bogies and dual-wheel carriers', doc: 'docs/ASSEMBLY.md' },
      { id: 'motors', title: 'Fit 8 TT motors and 16 wheels', doc: 'docs/ASSEMBLY.md' },
      { id: 'wire', title: 'Wire 4x TB6612 (8 channels)', doc: 'docs/WIRING.md' },
      { id: 'flash', title: 'Flash firmware', action: 'firmware.upload', check: "link == 'real' and state != 'boot'" },
      { id: 'batt', title: 'Charge the 2S pack (above 7.0 V)', doc: 'docs/BRINGUP.md', check: "vbat_mv > 7000 and 'low_batt' not in faults" },
      { id: 'imu', title: 'Calibrate the IMU (rover still)', action: 'mode.calibrate_imu', doc: 'docs/BRINGUP.md' },
      { id: 'imuchk', title: 'Check the IMU reads level and still', action: 'skill.imu_check', check: 'imu_check.pass' },
      { id: 'chan', title: 'Check each drive channel direction (wheels lifted)', action: 'skill.channel_test', doc: 'docs/BRINGUP.md' },
      { id: 'susp', title: 'Check bogies swing freely', action: 'skill.suspension_check', doc: 'docs/BRINGUP.md' },
      { id: 'phone', title: 'Mount the iPhone on the mast and pair', doc: 'docs/BRINGUP.md' },
    ],
    // top-level manifest `skills:` (setup skills, SKILL ids 64-127)
    skills: {
      imu_check: { id: 64, expect: 1, ranges: { noise_dps: [0, 0.5], accel_g: [0.9, 1.1] }, title: 'IMU check', needs: ['disarmed'], timeout_s: 10,
        description: 'Hold still 1 s: reports pitch, roll and gyro bias; PASS when the gyro is still (bias < 1 deg/s, noise < 0.5 deg/s) and |a| is 1 g' },
      channel_test: { id: 65, expect: 8, arg: 40, title: 'Drive channel test', needs: ['disarmed', 'lifted'], timeout_s: 20,
        description: 'Spins each of the 8 channels (lff lfr lrf lrr rff rfr rrf rrr) forward then back for 0.4 s at arg % duty, in order, one LOG line per channel' },
      suspension_check: { id: 66, expect: 12, ranges: { swing_deg: [0, 40] }, title: 'Suspension check', needs: ['disarmed'], timeout_s: 30,
        description: "Sim: drives over the 60 mm step lane and reports each bogie's swing. Hardware: a manual check (ACK 1 + LOG): swing each bogie by hand, both must reach the 35 deg stops and fall back freely" },
    },
    firmware: { project: 'firmware', envs: ['rover_esp32s3'], default_env: 'rover_esp32s3', monitor_baud: 115200 },
    tune: { groups: [
      { title: 'Driving', params: ['max_speed_mm_s', 'max_turn_mrad_s', 'max_accel_mm_s2', 'turn_slip_gain'] },
      { title: 'Safety', params: ['cmd_timeout_ms', 'fall_angle_deg'] },
    ], charts: [
      { title: 'Side speeds', unit: 'mm/s', series: ['v_left', 'v_right', 'cmd_v'] },
      { title: 'Turn rate', unit: 'deg/s', series: ['yaw_rate_dps'] },
      { title: 'Attitude', unit: 'deg', series: ['pitch_deg', 'roll'] },
      { title: 'Battery', unit: 'mV', series: ['vbat_mv'] },
    ] },
    missions: { skills: ['go_to', 'check_place', 'follow', 'patrol', 'explore'] },
    sim: { scenarios: ['default'], terrains: ['flat', 'rough', 'rocks', 'step', 'ramp'] },
  },
  crab: {
    live: { instrument: 'ui/instrument.js', controls: ['drive', 'strafe', 'gait'] },
    setup: [
      { id: 'print', title: 'Print shell, coxa brackets, femurs, tibias', doc: 'docs/ASSEMBLY.md' },
      { id: 'ids', title: 'Set servo IDs 1-18 on the bus', doc: 'docs/WIRING.md' },
      { id: 'wire', title: 'Wire the servo bus and power branches', doc: 'docs/WIRING.md' },
      { id: 'flash', title: 'Flash firmware', action: 'firmware.upload', check: "link == 'real' and state != 'boot'" },
      { id: 'batt', title: 'Charge the 3S pack (above 11.0 V)', doc: 'docs/BRINGUP.md', check: "vbat_mv > 11000 and 'low_batt' not in faults" },
      { id: 'scan', title: 'Scan the servo bus (all 18 answer)', action: 'skill.servo_scan', check: 'servo_scan.pass', doc: 'docs/BRINGUP.md' },
      { id: 'zero', title: 'Zero all 18 servos (legs straight) and fit the horns', action: 'skill.zero_pose', doc: 'docs/BRINGUP.md' },
      { id: 'imu', title: 'Calibrate the IMU (crab still)', action: 'mode.calibrate_imu', doc: 'docs/BRINGUP.md' },
      { id: 'imuchk', title: 'Check the IMU reads level and still', action: 'skill.imu_check', check: 'imu_check.pass' },
      { id: 'stand', title: 'First stand-up (supported)', action: 'skill.stand_test', check: 'stand_test.pass', doc: 'docs/BRINGUP.md' },
      { id: 'phone', title: 'Mount the iPhone cradle and pair', doc: 'docs/BRINGUP.md' },
    ],
    skills: {
      imu_check: { id: 64, expect: 1, ranges: { noise_dps: [0, 0.5] }, title: 'IMU check', needs: ['disarmed'], timeout_s: 10,
        description: 'Hold still 1 s: reports pitch, roll and gyro bias; PASS when the gyro is still (bias < 1 deg/s, noise < 0.5 deg/s) and |a| is 1 g' },
      servo_scan: { id: 65, expect: 18, ranges: { volt: [9.0, 13.0], temp: [0, 60] }, title: 'Servo bus scan', needs: ['disarmed'], timeout_s: 10,
        description: 'Pings servo ids 1-18 on the STS bus, one LOG line per servo (id, joint, position, voltage, temperature); PASS when all 18 answer within limits' },
      zero_pose: { id: 66, expect: 1, ranges: { max_err_deg: [0, 5] }, arg: 60, title: 'Zero pose (horn alignment)', needs: ['disarmed', 'lifted'], timeout_s: 15,
        description: 'Torque on, every joint to 0 (legs straight and flat) for fitting the horns; holds for arg seconds (default 60) or until stopped, then goes limp' },
      stand_test: { id: 67, expect: 1, ranges: { max_tilt_deg: [0, 10] }, title: 'Stand test', needs: ['disarmed'], timeout_s: 20,
        description: 'Stands up, holds 3 s, sits down; PASS when the body reached body_height_mm (+-20 %) and stayed level (< 10 deg)' },
    },
    firmware: { project: 'firmware', envs: ['crab_esp32s3'], default_env: 'crab_esp32s3', monitor_baud: 115200 },
    tune: { groups: [
      { title: 'Gait', params: ['gait', 'step_height_mm', 'stride_mm', 'body_height_mm', 'cycle_s'] },
      { title: 'Limits', params: ['max_speed_mm_s', 'max_turn_mrad_s', 'cmd_timeout_ms'] },
    ], charts: [
      { title: 'Body speed', unit: 'mm/s', series: ['cmd_v', 'v_left', 'v_right'] },
      { title: 'Turn rate', unit: 'deg/s', series: ['yaw_rate_dps'] },
      { title: 'Attitude', unit: 'deg', series: ['pitch_deg', 'roll'] },
      { title: 'Battery', unit: 'mV', series: ['vbat_mv'] },
    ] },
    missions: { skills: ['go_to', 'check_place', 'come_here', 'follow', 'sidestep', 'patrol'] },
    sim: { scenarios: ['default'], terrains: ['flat', 'rough', 'rocks', 'ramp'] },
  },
};

// Training jobs per robot (mirrors robots/<id>/training/jobs.py; config = defaults the form is built from).
// Enum convention: an array of strings is a choice list whose first entry is the default.
export const JOBS = {
  flamy: [
    { kind: 'lqr', title: 'LQR synthesis', description: 'Linearise the MuJoCo model at upright and solve the Riccati equation, mapped onto the cascaded PID gains.', config: { phone_mass_g: 174, q_pitch: 80, q_speed: 4, r: 1 } },
    { kind: 'cem_gains', title: 'Gain search', description: 'Cross-entropy search over Kp, Kd and the speed loop, scored on push recovery, tracking and effort.', config: { generations: 10, population: 32, phone_mass_g: 174 } },
    { kind: 'eval', title: 'Evaluation', description: 'Run the current gains through randomised pushes and phone-mass error. Reports falls and settle time.', config: { episodes: 20, push_n: 2.0, mass_error_g: 40 } },
  ],
  rover: [
    { kind: 'eval', title: 'Evaluation', description: 'Drive the rover through the eval scenarios and report tracking, tip-over margin and stalls.', config: { episodes: 12, terrain: ['rough', 'flat', 'rocks', 'step', 'ramp'], speed_m_s: 0.25 } },
    { kind: 'terrain_sweep', title: 'Terrain sweep', description: 'Every terrain at three speeds. Finds where the 16 wheels lose traction or a bogie hits its stop.', config: { speeds: 3, duration_s: 20, include_step: true } },
  ],
  crab: [
    { kind: 'gait_search', title: 'Gait search', description: 'Search step height, stride and cycle time for one gait, scored on speed, body sway and slip.', config: { generations: 8, population: 24, gait: ['tripod', 'ripple', 'wave'], method: ['cem', 'random'], randomize_terrain: true } },
    { kind: 'eval', title: 'Evaluation', description: 'Walk the current gait across the test terrains. Reports speed, sway and stumbles.', config: { episodes: 10, gait: ['tripod', 'ripple', 'wave'], terrain: ['flat', 'rough', 'rocks', 'ramp'] } },
  ],
};

const human = (s) => String(s || '').replace(/_/g, ' ').replace(/^./, c => c.toUpperCase());
export const KIND_LABEL = {
  two_wheel_balancer: 'Two-wheel balancer', double_bogie_rover: 'Sixteen-wheel bogie rover', rocker_bogie_rover: 'Six-wheel rocker-bogie rover', radial_hexapod: 'Radial hexapod',
};
export const kindLabel = (k) => KIND_LABEL[k] || human(k);

/** Firmware pins from manifest boards: {board: {pio_env, ...gpio}} (nested dc block flattened with a prefix). */
function pinsFrom(m) {
  const out = {};
  for (const [id, b] of Object.entries(m.firmware?.boards || {})) {
    const row = {};
    for (const [k, v] of Object.entries(b)) {
      if (v && typeof v === 'object' && !Array.isArray(v)) for (const [k2, v2] of Object.entries(v)) row[`${k}.${k2}`] = v2;
      else row[k] = v;
    }
    out[id] = row;
  }
  return out;
}

export function buildDescriptor(m, extra = {}) {
  const id = m.id;
  const block = m.workspace || WORKSPACE_BLOCKS[id] || {};
  const base = `/robots/${id}/`;
  const setupDone = extra.setupDone || {};
  const skillsMap = m.skills || block.skills || {};
  const skillList = Object.entries(skillsMap).map(([name, k]) => ({ name, arg: 0, timeout_s: 10, ...k }));
  const steps = (block.setup || []).map(s => ({
    id: s.id, title: s.title, doc_url: s.doc ? base + s.doc : null, action: s.action || null,
    done: !!setupDone[s.id], done_at: setupDone[s.id] || null,
    ...(s.check ? { check: s.check, check_status: extra.checks?.[s.id]?.check_status || 'unknown', auto: !!extra.checks?.[s.id]?.auto, ...(extra.checks?.[s.id]?.check_error ? { check_error: extra.checks[s.id].check_error } : {}) } : {}),
    ...(/^skill\./.test(s.action || '') && skillsMap[s.action.slice(6)] ? { skill: (({ id, title, description, needs }) => ({ name: s.action.slice(6), id, title, description, needs }))(skillsMap[s.action.slice(6)]) } : {}),
  }));
  const params = (m.params_schema || m.params || []).map(p => ({ ...p }));
  const fwStatus = m.firmware?.status || (id === 'flamy' ? 'ready' : 'planned');
  const renders = m.renders?.length ? m.renders : (RENDERS[id] || []).map(f => `${base}cad/renders/${f}`);
  const docNames = [...new Set((block.setup || []).map(s => s.doc).filter(Boolean).map(d => d.split('#')[0]))];
  return {
    id, name: m.name || id, kind: m.kind, glyph: block.accent_glyph || id, version: m.version || '0.1.0',
    status: extra.status || 'sim', capabilities: m.capabilities || [],
    drive: m.drive || {}, holonomic: m.drive?.interface === 'holonomic',
    joints: m.joints || [], physical: m.physical || {}, mass_properties: m.mass_properties || {}, components: m.components || {},
    layout: m.layout, suspension: m.suspension,
    params_schema: params,
    tune_groups: block.tune?.groups || [],
    tune_charts: block.tune?.charts || [],
    skills: skillList,
    pages: PAGE_IDS.slice(),
    live: { instrument_url: block.live?.instrument ? base + block.live.instrument : null, controls: block.live?.controls || ['drive'] },
    setup: { steps, progress: steps.length ? steps.filter(s => s.done).length / steps.length : 0 },
    firmware: {
      project_exists: id === 'flamy', envs: block.firmware?.envs || [], default_env: block.firmware?.default_env || null,
      monitor_baud: block.firmware?.monitor_baud || 115200, status: fwStatus, pins: pinsFrom(m), pio_available: extra.pioAvailable ?? true,
      servo_ids: m.firmware?.servo_ids,
    },
    training: { jobs: (JOBS[id] || []).map(j => ({ ...j })), history: extra.trainHistory || [] },
    sim: { available: m.sim_available !== false, error: m.sim_error || null, scenarios: block.sim?.scenarios || [], terrains: block.sim?.terrains || [] },
    missions: { skills: block.missions?.skills || [], history: extra.missionHistory || [] },
    hardware: { renders, docs: docNames.map(d => ({ title: human(d.split('/').pop().replace(/\.md$/i, '').toLowerCase()), url: base + d })), bom: m.components || {},
      urdf_url: m.urdf_url !== undefined ? m.urdf_url : `${base}urdf/${id}.urdf` },
    link: { last_addr: extra.lastAddr || null },
    data_dir: `studio/data/workspaces/${id}`,
  };
}

export function cardFrom(d, extra = {}) {
  return {
    id: d.id, name: d.name, kind: d.kind, glyph: d.glyph, render_url: d.hardware?.renders?.[0] || null,
    status: extra.status || d.status || 'offline', sim_available: d.sim?.available !== false,
    setup_progress: d.setup?.progress || 0, last_session: extra.lastSession || null,
    firmware_status: d.firmware?.status || 'planned',
  };
}

// ---------------------------------------------------------------- demo content
const ago = (s) => new Date(Date.now() - s * 1000).toISOString();
const t = (s) => Date.now() / 1000 - s;

export const DEMO = {
  flamy: {
    status: 'sim', lastSession: ago(60 * 40), lastAddr: '192.168.1.42',
    setupDone: { print: ago(86400 * 9), wire: ago(86400 * 8), vref: ago(86400 * 8), flash: ago(86400 * 7), imu: ago(86400 * 7), wheels: ago(86400 * 6), com: ago(86400 * 5) },
    trainHistory: [
      { job_id: 'f1', kind: 'lqr', status: 'done', t: t(7200), params: { kp_pitch: 0.341, kd_pitch: 0.0302, kp_speed: 0.0381, ki_speed: 0.0041 }, config: { phone_mass_g: 174 }, result: { gains: { kp_pitch: 0.341, kd_pitch: 0.0302, kp_speed: 0.0381, ki_speed: 0.0041 }, poles: ['−7.9 ± 3.1i', '−2.4', '−0.86'] } },
      { job_id: 'f2', kind: 'eval', status: 'done', t: t(6900), config: { episodes: 20 }, result: { falls: 2, episodes: 20, settle_s: 0.81, max_tilt_deg: 11.2, push_recovery_n: 2.2 } },
      { job_id: 'f3', kind: 'cem_gains', status: 'done', t: t(3600), params: { kp_pitch: 0.352, kd_pitch: 0.0316, kp_speed: 0.0412, ki_speed: 0.0052 }, config: { generations: 10, population: 32 }, result: { gains: { kp_pitch: 0.352, kd_pitch: 0.0316, kp_speed: 0.0412, ki_speed: 0.0052 }, score: 0.412, push_recovery_n: 3.4, settle_s: 0.62 } },
    ],
    missionHistory: [],  // Flamy's history is streamed live by the demo (photos come from the fake camera)
  },
  rover: {
    status: 'sim', lastSession: ago(86400 * 1 + 3600 * 3),
    setupDone: { print: ago(86400 * 4), motors: ago(86400 * 3), wire: ago(86400 * 2), flash: ago(86400 * 2), batt: ago(86400 * 2), imu: ago(3600 * 20), imuchk: ago(3600 * 20) },
    trainHistory: [
      { job_id: 'r1', kind: 'terrain_sweep', status: 'done', t: t(86400 + 5000), config: { speeds: 3, duration_s: 20 }, result: { terrains: 5, worst: 'step', stalls: 1, max_bogie_deg: 31.2, traction_loss_pct: 6.4 } },
      { job_id: 'r2', kind: 'eval', status: 'done', t: t(86400 + 1200), config: { episodes: 12, terrain: 'rocks' }, result: { episodes: 12, tip_overs: 0, track_rmse_mm_s: 38.5, mean_speed_m_s: 0.24, stalls: 0 } },
    ],
    missionHistory: [
      { id: 'rm1', t: t(86400 + 9000), title: 'Patrol the hallway and come back', status: 'done', steps: [{ label: 'Understand request', status: 'done' }, { label: 'Go to Hallway', status: 'done' }, { label: 'Return to Charging dock', status: 'done' }, { label: 'Report', status: 'done' }], report: { text: 'Hallway patrol done. Nothing new on the floor.', verdict: 'Clear', confidence: 0.86 } },
      { id: 'rm2', t: t(86400 + 7000), title: 'Is the garden door open?', status: 'failed', steps: [{ label: 'Understand request', status: 'done' }, { label: 'Go to Front door', status: 'failed' }, { label: 'Report', status: 'queued' }], report: { text: 'Stopped at the door sill: front bogie at its 35° stop.', verdict: 'Stopped', confidence: 0.7 } },
    ],
  },
  crab: {
    status: 'sim', lastSession: ago(60 * 60 * 5),
    setupDone: { print: ago(86400 * 6), ids: ago(86400 * 5), wire: ago(86400 * 4), flash: ago(86400 * 3), batt: ago(86400 * 3) },
    trainHistory: [
      { job_id: 'c1', kind: 'gait_search', status: 'done', t: t(3600 * 26), params: { gait: 0, step_height_mm: 32, stride_mm: 74, cycle_s: 0.82 }, config: { generations: 8, population: 24, gait: 'tripod', method: 'cem' }, result: { gait: 'tripod', step_height_mm: 32, stride_mm: 74, cycle_s: 0.82, speed_m_s: 0.142, sway_deg: 2.1, score: 0.71 } },
      { job_id: 'c2', kind: 'eval', status: 'done', t: t(3600 * 25), config: { episodes: 10, gait: 'tripod', terrain: 'rough' }, result: { episodes: 10, stumbles: 1, speed_m_s: 0.131, sway_deg: 3.4, slip_pct: 4.2 } },
      { job_id: 'c3', kind: 'gait_search', status: 'done', t: t(3600 * 6), params: { gait: 1, step_height_mm: 38, stride_mm: 58, cycle_s: 1.1 }, config: { generations: 8, population: 24, gait: 'ripple', method: 'cem' }, result: { gait: 'ripple', step_height_mm: 38, stride_mm: 58, cycle_s: 1.10, speed_m_s: 0.097, sway_deg: 1.2, score: 0.64 } },
    ],
    missionHistory: [
      { id: 'cm1', t: t(3600 * 5.5), title: 'Sidestep along the sofa to the window', status: 'done', steps: [{ label: 'Understand request', status: 'done' }, { label: 'Sidestep to Living room window', status: 'done' }, { label: 'Report', status: 'done' }], report: { text: 'At the living room window, facing the sofa the whole way.', verdict: 'Arrived', confidence: 0.93 } },
    ],
  },
};

/** Result of a finished demo job, per robot and kind. */
export function demoJobResult(robot, kind, config = {}) {
  const r = (a, b, d = 2) => +(a + Math.random() * (b - a)).toFixed(d);
  if (robot === 'crab' && kind === 'gait_search') return { gait: config.gait || 'tripod', step_height_mm: Math.round(r(28, 40, 0)), stride_mm: Math.round(r(55, 80, 0)), cycle_s: r(0.75, 1.1), speed_m_s: r(0.11, 0.15, 3), sway_deg: r(1, 3, 1), score: r(0.6, 0.75) };
  if (robot === 'crab') return { episodes: config.episodes || 10, stumbles: Math.round(r(0, 2, 0)), speed_m_s: r(0.1, 0.14, 3), sway_deg: r(2, 4, 1), slip_pct: r(2, 6, 1) };
  if (robot === 'rover' && kind === 'terrain_sweep') return { terrains: 5, worst: 'step', stalls: Math.round(r(0, 2, 0)), max_bogie_deg: r(28, 34, 1), traction_loss_pct: r(4, 8, 1) };
  if (robot === 'rover') return { episodes: config.episodes || 12, tip_overs: 0, track_rmse_mm_s: r(30, 45, 1), mean_speed_m_s: r(0.2, 0.26), stalls: 0 };
  return null;
}

/** Default values of a job config (an enum list defaults to its first entry). */
export function defaultsOf(cfg = {}) {
  return Object.fromEntries(Object.entries(cfg).map(([k, v]) => [k, isEnum(v) ? v[0] : v]));
}
export const isEnum = (v) => Array.isArray(v) && v.length > 0 && v.every(x => typeof x === 'string');
