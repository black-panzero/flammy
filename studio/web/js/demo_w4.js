// Demo-mode backend for Setup actions + checks and Tune snapshots (W4).
// Speaks the messages a real Studio sends (see views/setup.js, views/tune.js):
//   UI → `action {name, step}`              → `setup_action {robot, step, action, status, lines[], result?}`
//   UI → `tune {action, name?, data?, job_id?}` → `tune_snapshots` / `tune_diff` / `tune_result`
// Robot output is scripted per robot so every bring-up step can be rehearsed without hardware.

const ago = (s) => new Date(Date.now() - s * 1000).toISOString();
const pad = (n) => String(n).padStart(2, '0');
const sign = (v, d = 2) => (v >= 0 ? '+' : '-') + Math.abs(v).toFixed(d);
const jitter = (a) => (Math.random() - 0.5) * 2 * a;

/** Scripted robot output for one action. Returns {lines: [[delay_ms, text]], result} or {refused}. */
function script(robot, action, attempt, ctx) {
  const armed = ctx.isArmed();
  if (action === 'skill.servo_scan') {
    if (armed) return { refused: 'Disarm first: the scan moves each servo a few degrees.' };
    const lines = [], joints = ['coxa', 'femur', 'tibia'];
    let failed = 0;
    for (let leg = 1; leg <= 6; leg++) for (let j = 0; j < 3; j++) {
      const id = (leg - 1) * 3 + j + 1;
      const hot = attempt === 1 && id === 11;
      const temp = hot ? 57 : Math.round(33 + Math.random() * 8 + j);
      const v = +(7.36 + jitter(0.05) - (id > 12 ? 0.04 : 0)).toFixed(2);
      const pos = Math.round(2048 + jitter(18));
      if (hot) failed++;
      lines.push([150 + Math.random() * 70, `servo id=${pad(id)} leg=${leg} joint=${joints[j]} pos=${pos} v=${v.toFixed(2)} temp=${temp} ${hot ? 'FAIL - over 55 °C: let it cool, check the horn is not binding' : 'ok'}`]);
    }
    return { lines: [[120, 'scan bus 1 Mbps, ids 1-18'], ...lines], result: { total: 18, passed: 18 - failed, failed } };
  }
  if (action === 'skill.servo_zero') {
    if (armed) return { refused: 'Disarm first.' };
    const lines = [];
    for (let id = 1; id <= 18; id++) {
      const off = Math.round(jitter(30));
      lines.push([90, `servo id=${pad(id)} offset=${sign(off, 0)} pos=2048 ok`]);
    }
    return { lines: [[150, 'zero: hold legs straight, writing offsets'], ...lines, [200, 'offsets saved to NVS ok']], result: { total: 18, passed: 18, failed: 0 } };
  }
  if (action === 'skill.channel_test') {
    if (armed) return { refused: 'Disarm first: each channel spins on its own.' };
    const names = ['LF-out', 'LF-in', 'LR-out', 'LR-in', 'RF-out', 'RF-in', 'RR-out', 'RR-in'];
    let failed = 0;
    const lines = names.map((n, i) => {
      const bad = attempt === 1 && i === 5;
      if (bad) failed++;
      const mm = Math.round(405 + jitter(14));
      const ma = Math.round(300 + jitter(25));
      return [420, bad
        ? `ch=${i + 1} motor=${n} dir=rev expected=fwd mm_s=${-mm} ma=${ma} FAIL - swap the motor leads on TB6612 #3 B`
        : `ch=${i + 1} motor=${n} dir=fwd expected=fwd mm_s=${mm} ma=${ma} ok`];
    });
    return { lines: [[150, 'channel test: 0.4 s forward pulse per channel'], ...lines], result: { total: 8, passed: 8 - failed, failed } };
  }
  if (action === 'skill.bogie_check') {
    const lines = ['LF', 'LR', 'RF', 'RR'].map(b => [380, `bogie=${b} angle=${sign(jitter(0.6), 1)} min=-34.${Math.floor(Math.random() * 9)} max=+35.${Math.floor(Math.random() * 9)} free ok`]);
    return { lines: [[150, 'swing each bogie by hand to both stops'], ...lines], result: { total: 4, passed: 4, failed: 0 } };
  }
  if (action === 'skill.stand_sweep') {
    if (armed) return { refused: 'Disarm first: the kickstand sweeps its full range.' };
    const lines = [0, 15, 30, 45, 60, 30, 0].map(c => [330, `stand cmd=${c} deg=${(c + jitter(0.8)).toFixed(1)} ma=${Math.round(c ? 180 + c * 4 + jitter(20) : 40)} ok`]);
    return { lines: [[150, 'kickstand sweep 0-60°'], ...lines], result: { total: 7, passed: 7, failed: 0 } };
  }
  if (action === 'skill.stand_up') {
    if (!armed) return { refused: 'Arm first: standing up needs the servos powered.' };
    return { lines: [[300, 'stand-up: legs to crouch ok'], [700, 'body lift 60 → 110 mm ok'], [600, 'level body pitch=+0.4 roll=-0.2 ok'], [300, 'standing ok']], result: { total: 4, passed: 4, failed: 0 } };
  }
  if (action === 'mode.calibrate_imu') {
    if (armed) return { refused: 'Disarm first: the robot must stay still.' };
    ctx.apply({ type: 'mode', mode: 'calibrate_imu' });
    return {
      lines: [[250, 'calibrating: keep still for 3 s'], [1100, `gyro bias x=${sign(jitter(0.02), 3)} y=${sign(jitter(0.02), 3)} z=${sign(jitter(0.02), 3)} dps ok`],
        [900, `accel level pitch=${sign(jitter(0.3))} roll=${sign(jitter(0.3))} ok`], [400, 'saved to NVS ok']],
      result: { total: 3, passed: 3, failed: 0 },
    };
  }
  if (action === 'mode.wheels_test') {
    if (robot !== 'flamy') return { refused: 'This robot has no wheels test mode.' };
    const lines = [];
    for (const w of ['left', 'right']) for (const dir of ['fwd', 'rev']) {
      const rps = +(1 + jitter(0.02)).toFixed(2);
      lines.push([650, `wheel=${w} dir=${dir} steps=3200 rps=${rps.toFixed(2)} ok`]);
    }
    return { lines: [[200, 'wheels test: one turn each way, unbalanced'], ...lines], result: { total: 4, passed: 4, failed: 0 } };
  }
  return { refused: `Unknown action ${action}` };
}

export function createW4(ctx) {
  // ctx: {emit, active(), params(), schema(id), apply(msg), isArmed(), history(id), setupDone(id), emitSetup(), later(ms, fn), phone()}
  const attempts = {};
  const checkOverride = { flamy: {}, rover: {}, crab: {} };
  const autoDone = { flamy: { flash: true }, rover: { flash: true }, crab: {} };

  function emitRun(robot, step, action, status, lines, result) {
    ctx.emit({ type: 'setup_action', robot, step, action, status, lines, ...(result ? { result } : {}) });
  }

  function runAction(m) {
    const robot = ctx.active(), action = m.name, step = m.step || null;
    const k = `${robot}:${action}`;
    attempts[k] = (attempts[k] || 0) + 1;
    const sc = script(robot, action, attempts[k], ctx);
    if (sc.refused) { emitRun(robot, step, action, 'refused', [], { reason: sc.refused }); return; }
    emitRun(robot, step, action, 'running', [], { total: sc.result.total });
    let t = 0;
    sc.lines.forEach(([dt, text], i) => {
      t += dt;
      ctx.later(t, () => { if (ctx.active() === robot) emitRun(robot, step, action, 'running', [text]); });
      if (i === sc.lines.length - 1) {
        ctx.later(t + 220, () => {
          const r = sc.result, ok = !r.failed;
          emitRun(robot, step, action, ok ? 'done' : 'failed', [], { ...r, ok, summary: ok ? `${r.passed} of ${r.total} passed` : `${r.failed} of ${r.total} failed` });
          if (step) {
            checkOverride[robot][step] = ok ? 'pass' : 'fail';
            if (ok && !ctx.setupDone(robot)[step]) { autoDone[robot][step] = true; ctx.markDone(robot, step); }
            ctx.emitSetup();
          }
        });
      }
    });
  }

  /** {step: {check_status, auto}} for the descriptor's setup steps. */
  function checks(robot) {
    const st = ctx.stateName?.() || '';
    const base = {
      flamy: { wire: 'pass', flash: 'pass', imu: 'pass', balance: ['balancing', 'armed_wait'].includes(st) ? 'pass' : 'unknown', phone: ctx.phone() ? 'pass' : 'fail' },
      rover: { flash: 'pass', imu: 'unknown', chan: 'unknown', phone: ctx.phone() ? 'pass' : 'unknown' },
      crab: { ids: 'unknown', flash: 'unknown', imu: 'unknown', stand: 'unknown', phone: 'unknown' },
    }[robot] || {};
    const out = {};
    for (const [step, s] of Object.entries({ ...base, ...checkOverride[robot] })) out[step] = { check_status: s, auto: !!autoDone[robot]?.[step] };
    return out;
  }

  // ---------------------------------------------------------------- tune snapshots
  const snaps = {};
  function seed(robot) {
    if (snaps[robot]) return snaps[robot];
    const defs = Object.fromEntries(ctx.schema(robot).map(p => [p.name, p.default]));
    const with_ = (patch) => ({ ...defs, ...patch });
    const S = {
      flamy: [
        { name: 'Factory defaults', created: ago(86400 * 9), params: defs },
        { name: 'Before gain search', created: ago(86400 * 2), params: with_({ kp_pitch: 0.30, kd_pitch: 0.026, kp_speed: 0.034 }) },
        { name: 'Carpet, phone docked', created: ago(3600 * 5), params: with_({ kp_pitch: 0.352, kd_pitch: 0.0316, kp_speed: 0.0412, ki_speed: 0.0052, pitch_trim_deg: 0.6, max_speed_mm_s: 420 }) },
      ],
      rover: [
        { name: 'Factory defaults', created: ago(86400 * 4), params: defs },
        { name: 'Tiled hallway', created: ago(86400 + 4000), params: with_({ turn_slip_gain: 1.9, max_accel_mm_s2: 450 }) },
      ],
      crab: [
        { name: 'Factory defaults', created: ago(86400 * 6), params: defs },
        { name: 'Ripple, rough floor', created: ago(3600 * 6), params: with_({ gait: 1, step_height_mm: 38, stride_mm: 58, cycle_s: 1.1 }) },
      ],
    };
    snaps[robot] = (S[robot] || [{ name: 'Factory defaults', created: ago(3600), params: defs }]).map(x => ({ ...x, params: { ...x.params } }));
    return snaps[robot];
  }
  const emitSnaps = (robot) => ctx.emit({ type: 'tune_snapshots', robot, items: seed(robot).map(x => ({ ...x, params: { ...x.params } })) });
  const result = (action, ok, reason) => ctx.emit({ type: 'tune_result', robot: ctx.active(), action, ok, ...(reason ? { reason } : {}) });

  function applyParams(params) {
    const cur = ctx.params();
    let n = 0;
    for (const [name, v] of Object.entries(params || {})) {
      if (!(name in cur) || typeof v !== 'number') continue;
      if (Math.abs(cur[name] - v) > 1e-9) { ctx.apply({ type: 'param_set', name, value: v }); n++; }
    }
    return n;
  }

  function tune(m) {
    const robot = ctx.active(), list = seed(robot);
    const find = (n) => list.find(x => x.name === n);
    switch (m.action) {
      case 'snapshots': emitSnaps(robot); return;
      case 'save': {
        const name = String(m.name || '').trim() || `Snapshot ${list.length + 1}`;
        const item = { name, created: new Date().toISOString(), params: { ...ctx.params() } };
        const i = list.findIndex(x => x.name === name);
        if (i >= 0) list[i] = item; else list.push(item);
        emitSnaps(robot); result('save', true); return;
      }
      case 'restore': {
        const s = find(m.name);
        if (!s) { result('restore', false, `No snapshot named "${m.name}"`); return; }
        applyParams(s.params); result('restore', true); return;
      }
      case 'diff': {
        const a = find(m.name), against = m.against ?? m.data?.against;
        const b = against === '@robot' || !against ? { params: ctx.params() } : find(against);
        if (!a || !b) { result('diff', false, 'Snapshot not found'); return; }
        const rows = ctx.schema(robot).map(p => ({ name: p.name, a: a.params[p.name], b: b.params[p.name], default: p.default }));
        ctx.emit({ type: 'tune_diff', robot, name: m.name, against: against || '@robot', rows }); return;
      }
      case 'import': {
        const d = m.data || {}, params = d.params || d;
        const known = new Set(ctx.schema(robot).map(p => p.name));
        const clean = Object.fromEntries(Object.entries(params).filter(([k, v]) => known.has(k) && typeof v === 'number'));
        if (!Object.keys(clean).length) { result('import', false, 'No parameters of this robot in that file'); return; }
        const name = String(m.name || d.name || 'Imported').trim();
        const item = { name, created: new Date().toISOString(), params: { ...Object.fromEntries(ctx.schema(robot).map(p => [p.name, p.default])), ...clean } };
        const i = list.findIndex(x => x.name === name);
        if (i >= 0) list[i] = item; else list.push(item);
        emitSnaps(robot); result('import', true); return;
      }
      case 'export': emitSnaps(robot); return;
      case 'apply_result': {
        const j = ctx.history(robot).find(x => x.job_id === m.job_id);
        const p = j && (j.params || j.result?.params || j.result?.gains);
        if (!p) { result('apply_result', false, 'That run has no parameters to apply'); return; }
        const n = applyParams(p);
        result('apply_result', true, n ? null : 'Already matches the robot');
        return;
      }
      default: result(m.action, false, `Unknown tune action ${m.action}`);
    }
  }

  return {
    checks,
    handle(m) {
      if (m.type === 'action' && typeof m.name === 'string') { runAction(m); return true; }
      if (m.type === 'tune') { tune(m); return true; }
      return false;
    },
  };
}
