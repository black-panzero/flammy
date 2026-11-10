// Demo-mode backend for Setup actions + checks and Tune snapshots (W4). Speaks the messages Studio sends
// (protocol/STUDIO_API.md "Setup" and "Tune", perceptx_studio/setup.py + tune.py), with robot LOG lines in
// the formats the rover / crab sims print, so every bring-up step can be rehearsed without hardware.
import { ROVER } from './data/rover.js';
import { WORKSPACE_BLOCKS } from './data/workspaces.js';
import { store } from './store.js';

const iso = () => new Date().toISOString();
const ago = (s) => new Date(Date.now() - s * 1000).toISOString();
const sign = (v, d = 2) => (v >= 0 ? '+' : '-') + Math.abs(v).toFixed(d);
const jitter = (a) => (Math.random() - 0.5) * 2 * a;
const slug = (s) => String(s).toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-|-$/g, '') || 'snapshot';

const CHANNELS = ['lff', 'lfr', 'lrf', 'lrr', 'rff', 'rfr', 'rrf', 'rrr'];
const CRAB_JOINTS = [];
for (let leg = 0; leg < 6; leg++) for (const j of ['coxa', 'femur', 'tibia']) CRAB_JOINTS.push(`leg${leg}_${j}`);

/** Robot output for one skill run: {lines: [[delay_ms, text]], ok, summary}. Mirrors robots/<id>/sim/*_sim.py. */
function script(robot, skill, attempt) {
  if (skill === 'imu_check') {
    const b = [jitter(0.03), jitter(0.03), jitter(0.03)], noise = 0.04 + Math.random() * 0.05;
    const line = `imu pitch_deg=${sign(jitter(0.4))} roll_deg=${sign(jitter(0.4))} gyro_bias_x=${sign(b[0], 3)} gyro_bias_y=${sign(b[1], 3)} gyro_bias_z=${sign(b[2], 3)} noise_dps=${noise.toFixed(3)}`
      + (robot === 'rover' ? ` accel_g=${(1 + jitter(0.01)).toFixed(3)}` : '') + ' ok';
    return { lines: [[1100, line]], ok: true, summary: `still (bias ${Math.max(...b.map(Math.abs)).toFixed(2)} deg/s, noise ${noise.toFixed(2)} deg/s)` };
  }
  if (skill === 'channel_test') {
    const bad = [];
    const lines = CHANNELS.map((c, i) => {
      const rev = attempt === 1 && i === 5;
      const f = Math.round(405 + jitter(15)), b = -Math.round(398 + jitter(15));
      if (rev) bad.push(c);
      return [850, `ch ${i + 1} name=${c} side=${i < 4 ? 'left' : 'right'} duty_pct=40 fwd_mm_s=${sign(rev ? b : f, 0)} back_mm_s=${sign(rev ? -b : b, 0)} dir=${rev ? 'rev' : 'fwd_back'} expected=fwd_back `
        + (rev ? 'FAIL - reversed (swap the motor leads)' : 'ok')];
    });
    return { lines, ok: !bad.length, summary: bad.length ? `check ${bad.join(', ')}` : '8/8 channels forward then back' };
  }
  if (skill === 'suspension_check') {
    const swing = [];
    const lines = (ROVER.joints || []).slice(0, 12).map((name, i) => {
      const s = i < 4 ? 24 + Math.random() * 9 : 8 + Math.random() * 10;
      swing.push(s);
      return [i ? 160 : 2600, `joint ${name} name=${name} swing_deg=${s.toFixed(1)} min_deg=${sign(-s / 2, 1)} max_deg=${sign(s / 2, 1)} ok`];
    });
    const b = swing.slice(0, 4);
    return { lines, ok: true, summary: `over the 60 mm step: 4 bogies swung ${Math.min(...b).toFixed(0)}-${Math.max(...b).toFixed(0)} deg` };
  }
  if (skill === 'servo_scan') {
    const bad = [];
    const lines = CRAB_JOINTS.map((j, k) => {
      const hot = attempt === 1 && k === 10;
      const temp = hot ? 61 : Math.round(28 + Math.random() * 6 + (k % 3));
      const volt = 11.7 - 0.15 - 0.02 * Math.floor(k / 3) + jitter(0.03);
      const deg = jitter(1.5), pos = Math.round(2048 + deg * 4096 / 360);
      if (hot) bad.push(k + 1);
      return [140, `servo ${k + 1} id=${k + 1} joint=${j} pos=${pos} deg=${sign(deg, 1)} volt=${volt.toFixed(1)} temp=${temp} ` + (hot ? 'FAIL - over temperature' : 'ok')];
    });
    return { lines, ok: !bad.length, summary: bad.length ? `${18 - bad.length}/18 ok, check id ${bad.join(', ')}` : '18/18 servos answer' };
  }
  if (skill === 'zero_pose') {
    const err = 0.6 + Math.random() * 1.2;
    return { lines: [[1800, `zero_pose joints=18 max_err_deg=${err.toFixed(1)} hold_s=60 ok - fit the horns straight; SKILL stop releases`]], ok: true, summary: `legs straight, max joint error ${err.toFixed(1)} deg` };
  }
  if (skill === 'stand_test') {
    const h = 108 + jitter(3), tilt = 1.5 + Math.random() * 2;
    return { lines: [[4200, `stand height_mm=${h.toFixed(0)} target_mm=110 max_tilt_deg=${tilt.toFixed(1)} ok`]], ok: true, summary: `stood 3 s at ${h.toFixed(0)} mm, level within ${tilt.toFixed(1)} deg` };
  }
  return null;
}

/** The same item parser as Studio (setup.parse_kv). */
function parseKv(line) {
  const [main, ...rest] = String(line).split(' - ');
  const note = rest.join(' - ').trim();
  const words = main.split(/\s+/).filter(Boolean);
  const label = [];
  for (const w of words) { if (w.includes('=')) break; label.push(w); }
  const last = words[words.length - 1];
  const verdict = ['ok', 'PASS', 'FAIL'].includes(last) ? last : null;
  if (verdict && label[label.length - 1] === verdict) label.pop();
  const out = { label: label.join(' '), kind: label[0] || '' };
  for (const m of main.matchAll(/(\w+)=(\S+)/g)) out[m[1]] = /^[+-]?\d+$/.test(m[2]) ? parseInt(m[2], 10) : Number.isFinite(Number(m[2])) ? Number(m[2]) : m[2];
  if (verdict) out.verdict = verdict;
  if (note) out.note = note;
  return out;
}

// Demo robots count as the sim: Setup (context "setup") refuses like Studio does off hardware, unless
// `?demo=1&hw=1` asks to preview the hardware-connected Setup flow (simulated output, for screenshots).
const HW = new URLSearchParams(location.search).get('hw') === '1';
const SETUP_REFUSAL = 'Setup is for the physical robot: connect it to run this check, or rehearse it in Simulate & Train';

export function createW4(ctx) {
  // ctx: {emit, active(), params(), schema(id), apply(msg), stateName(), history(id), setupDone(id), emitSetup(), later(ms, fn), phone()}
  ctx = { manifestSkills: (id) => WORKSPACE_BLOCKS[id]?.skills || {}, setupSteps: (id) => WORKSPACE_BLOCKS[id]?.setup || [],
    vbat: () => store.get('robot')?.vbat_mv ?? 0, ...ctx };
  const attempts = {};
  const results = { flamy: {}, rover: {}, crab: {} };    // skill -> last finished result (for `<skill>.pass` checks)
  let run = null;

  const skillSpec = (robot, name) => (ctx.manifestSkills(robot) || {})[name];

  function message(r, extra = {}) {
    const passed = r.items.filter(it => it.verdict === 'ok' || it.verdict === 'PASS').length;
    const m = { type: 'setup_action', robot: r.robot, step: r.step, action: r.action, skill: r.name, context: r.context, status: r.status, lines: [...r.lines] };
    m.result = r.result ? { ...r.result, total: r.spec.expect } : { total: r.spec.expect, passed, failed: r.items.length - passed, items: [...r.items] };
    return { ...m, ...extra };
  }
  let curContext = 'setup';
  const refuse = (robot, action, step, reason, extra = {}) =>
    ctx.emit({ type: 'setup_action', robot, step, action, context: curContext, status: 'refused', lines: [], reason, ...extra });

  function finish(r, ok, summary, reason) {
    if (r.status !== 'running') return;
    r.lines.push(`skill ${r.name} done ${ok ? 'PASS' : 'FAIL'} ${summary}`.trim());
    const passed = r.items.filter(it => it.verdict === 'ok' || it.verdict === 'PASS').length;
    r.status = ok ? 'done' : 'failed';
    r.result = { pass: ok, summary, items: r.items, passed, failed: r.items.length - passed, duration_s: +((Date.now() - r.t0) / 1000).toFixed(2), link: 'sim', t: iso(), t_unix: Date.now() / 1000, ...(reason ? { reason } : {}) };
    if (r.context === 'setup') results[r.robot][r.name] = r.result;   // only hardware runs count for Setup checks
    ctx.emit(message(r, reason ? { reason } : {}));
    if (run === r) run = null;
    ctx.emitSetup();
  }

  function action(m) {
    const context = m.context === 'sim' ? 'sim' : 'setup';
    curContext = context;
    const robot = ctx.active(), name = String(m.name || ''), step = context === 'sim' ? null : m.step ?? null;
    if (name.startsWith('firmware.')) {
      ctx.emit({ type: 'setup_action', robot, step, action: name, context, status: 'done', lines: [`firmware ${name.slice(9)} started: progress on the Firmware page`] });
      return;
    }
    if (context === 'setup' && !HW && (name.startsWith('mode.') || name.startsWith('skill.'))) { refuse(robot, name, step, SETUP_REFUSAL); return; }
    if (name.startsWith('mode.')) {
      const mode = name.slice(5);
      ctx.apply({ type: 'mode', mode });
      ctx.emit({ type: 'setup_action', robot, step, action: name, context, status: 'done', lines: [`MODE ${mode} sent`] });
      return;
    }
    if (!name.startsWith('skill.')) { refuse(robot, name, step, `unknown action '${name}' (use mode.<mode>, firmware.<action> or skill.<name>)`); return; }
    const skill = name.slice(6), spec = skillSpec(robot, skill);
    if (!spec) { refuse(robot, name, step, `${robot} has no skill '${skill}'`); return; }
    if (m.stop) {
      if (run && run.name === skill) finish(run, false, 'stopped');
      else ctx.emit({ type: 'setup_action', robot, step, action: name, context, status: 'done', lines: [`SKILL ${skill} stop sent`] });
      return;
    }
    if (run && run.status === 'running') { refuse(robot, name, step, `${run.spec.title} is still running`); return; }
    const needs = spec.needs || [], st = ctx.stateName();
    if (needs.includes('disarmed') && st !== 'idle') {
      refuse(robot, name, step, st === 'estop' ? 'ESTOP latched: arm and disarm once to clear it' : `Disarm first (state ${st})`, { skill, needs, needs_confirm: false });
      return;
    }
    if (needs.includes('armed') && !['active', 'balancing', 'armed_wait'].includes(st)) { refuse(robot, name, step, 'Arm first', { skill, needs, needs_confirm: false }); return; }
    if (needs.includes('lifted') && !m.confirm) { refuse(robot, name, step, 'Lift the robot first and confirm', { skill, needs, needs_confirm: true }); return; }

    const k = `${robot}:${skill}`;
    attempts[k] = (attempts[k] || 0) + 1;
    const sc = script(robot, skill, attempts[k]);
    if (!sc) { refuse(robot, name, step, 'the robot firmware does not know this skill (update the firmware)'); return; }
    const r = run = { robot, context, step, action: name, name: skill, spec: { ...spec, title: spec.title || skill }, status: 'running', lines: [`skill ${skill} start`], items: [], result: null, t0: Date.now() };
    ctx.emit(message(r));
    let t = 0;
    for (const [dt, text] of sc.lines) {
      t += dt;
      ctx.later(t, () => {
        if (r.status !== 'running' || ctx.active() !== robot) return;
        r.lines.push(text);
        const kv = parseKv(text);
        if (kv.verdict) r.items.push(kv);
        ctx.emit(message(r));
      });
    }
    ctx.later(t + 300, () => { if (ctx.active() === robot) finish(r, sc.ok, sc.summary); else finish(r, false, 'workspace switched', 'workspace switched'); });
  }

  /** {step: {check_status, auto}}: the manifest checks, evaluated the way Studio would on the sim link. */
  function checks(robot) {
    const vbat = ctx.vbat?.() ?? 0;
    const out = {};
    for (const s of ctx.setupSteps(robot) || []) {
      if (!s.check) continue;
      if (!HW) { out[s.id] = { check_status: 'unknown', check_error: 'no hardware link', auto: false }; continue; }
      const c = s.check;
      let st = 'unknown';
      const m = /^(\w+)\.pass$/.exec(c);
      if (m) st = results[robot]?.[m[1]] ? (results[robot][m[1]].pass ? 'pass' : 'fail') : 'unknown';
      else if (/link == 'real'/.test(c)) st = 'pass';                 // hw preview: pretend the robot answers on its own link
      else if (/vbat_mv > (\d+)/.test(c)) st = robot === ctx.active() && vbat ? (vbat > Number(/vbat_mv > (\d+)/.exec(c)[1]) ? 'pass' : 'fail') : 'unknown';
      out[s.id] = { check_status: st, auto: false };                  // a sim never ticks real-robot steps
    }
    return out;
  }
  // Studio re-evaluates checks ~1 Hz and broadcasts `setup` when one changes
  let lastChecks = '';
  (function poll() {
    ctx.later(1500, () => {
      const k = JSON.stringify(checks(ctx.active()));
      if (k !== lastChecks) { lastChecks = k; ctx.emitSetup(); }
      poll();
    });
  })();

  // ---------------------------------------------------------------- tune snapshots
  const snaps = {};
  const defaultsOf = (robot) => Object.fromEntries(ctx.schema(robot).map(p => [p.name, p.default]));
  function seed(robot) {
    if (snaps[robot]) return snaps[robot];
    const defs = defaultsOf(robot);
    const mk = (name, t, source, patch = {}) => ({ id: `${t.slice(0, 19).replace(/[-:]/g, '').replace('T', '-')}-${slug(name)}`, name, t, source, params: { ...defs, ...patch } });
    const S = {
      flamy: [mk('param save', ago(86400 * 2), 'param_save'), mk('Before gain search', ago(86400 * 2 - 60), 'save', { kp_pitch: 1.2, kd_pitch: 0.05 }),
        mk('Carpet, phone docked', ago(3600 * 5), 'save', { kd_pitch: 0.062, kp_speed: 0.021, pitch_trim_deg: 0.6, max_speed_mm_s: 700 })],
      rover: [mk('param save', ago(86400 * 4), 'param_save'), mk('Tiled hallway', ago(86400 + 4000), 'save', { turn_slip_gain: 1.9, max_accel_mm_s2: 450 })],
      crab: [mk('param save', ago(86400 * 6), 'param_save'), mk('Ripple, rough floor', ago(3600 * 6), 'save', { gait: 1, step_height_mm: 38, stride_mm: 58, cycle_s: 1.1 })],
    };
    snaps[robot] = S[robot] || [mk('param save', ago(3600), 'param_save')];
    return snaps[robot];
  }
  const listOf = (robot) => seed(robot).map(({ id, name, t, source, note }) => ({ id, name, t, source, note: note ?? null, count: Object.keys(seed(robot).find(x => x.id === id).params).length }))
    .sort((a, b) => b.t.localeCompare(a.t));
  const emitSnaps = (robot) => ctx.emit({ type: 'tune_snapshots', robot, snapshots: listOf(robot) });
  const ok = (action, kw = {}) => ctx.emit({ type: 'tune_result', robot: ctx.active(), action, ok: true, ...kw });
  const err = (action, error) => ctx.emit({ type: 'tune_result', robot: ctx.active(), action, ok: false, error });

  function add(robot, name, params, source) {
    const t = iso();
    const known = new Set(ctx.schema(robot).map(p => p.name));
    const clean = Object.fromEntries(Object.entries(params || {}).filter(([k, v]) => known.has(k) && typeof v === 'number'));
    const snap = { id: `${t.slice(0, 19).replace(/[-:]/g, '').replace('T', '-')}-${slug(name)}`, name, t, source, params: clean };
    seed(robot).push(snap);
    return { id: snap.id, name, t, source, note: null, count: Object.keys(clean).length };
  }
  function find(robot, ref) {
    const list = seed(robot);
    return list.find(x => x.id === ref) || [...list].sort((a, b) => b.t.localeCompare(a.t)).find(x => x.name === ref) || null;
  }
  function resolve(robot, ref) {
    ref = ref == null || ref === '' || ref === 'default' || ref === 'defaults' ? '@default' : String(ref);
    if (ref === '@default') return ['@default', defaultsOf(robot)];
    if (ref === '@robot' || ref === 'live') return ['@robot', { ...ctx.params() }];
    if (ref === '@saved') { const s = [...seed(robot)].sort((a, b) => b.t.localeCompare(a.t)).find(x => x.source === 'param_save'); if (!s) throw new Error('no saved params yet (PARAM_SAVE writes one)'); return ['@saved', s.params]; }
    const s = find(robot, ref); if (!s) throw new Error(`${robot} has no snapshot '${ref}'`);
    return [s.name, s.params];
  }
  function applyParams(params) {
    const cur = ctx.params(), applied = [], skipped = [];
    for (const [name, v] of Object.entries(params || {})) {
      if (!(name in cur) || typeof v !== 'number') { skipped.push(name); continue; }
      ctx.apply({ type: 'param_set', name, value: v }); applied.push(name);
    }
    return [applied, skipped];
  }

  function tune(m) {
    const robot = ctx.active(), a = m.action;
    try {
      switch (a) {
        case 'snapshots': emitSnaps(robot); return;
        case 'save': {
          const snap = add(robot, String(m.name || '').trim() || `snapshot ${iso().slice(0, 19).replace('T', ' ')}`, m.params || ctx.params(), 'save');
          ok(a, { snapshot: snap }); emitSnaps(robot); return;
        }
        case 'restore': {
          const s = find(robot, String(m.id || m.name || '')); if (!s) throw new Error(`${robot} has no snapshot '${m.id || m.name}'`);
          const [applied, skipped] = applyParams(s.params);
          if (m.save) ctx.apply({ type: 'param_save' });
          ok(a, { id: s.id, name: s.name, applied, skipped, saved: !!m.save }); return;
        }
        case 'delete': {
          const s = find(robot, String(m.id || m.name || '')); if (!s) throw new Error(`${robot} has no snapshot '${m.id || m.name}'`);
          snaps[robot] = seed(robot).filter(x => x !== s);
          ok(a, { id: s.id, name: s.name }); emitSnaps(robot); return;
        }
        case 'diff': {
          const aRef = m.a || m.name || m.id || '@robot', bRef = m.b || m.against || '@default';
          const [la, A] = resolve(robot, aRef), [lb, B] = resolve(robot, bRef);
          const schema = ctx.schema(robot);
          const rows = [];
          for (const p of schema) {
            if (!(p.name in A) && !(p.name in B)) continue;
            const va = A[p.name] ?? null, vb = B[p.name] ?? null;
            const changed = va == null || vb == null || Math.abs(va - vb) > 1e-6 * Math.max(1, Math.abs(va));
            if (!changed && !m.all) continue;
            rows.push({ id: p.id, name: p.name, unit: p.unit || '', group: null, a: va, b: vb, delta: va != null && vb != null ? vb - va : null, changed });
          }
          ctx.emit({ type: 'tune_diff', robot, a: aRef, b: bRef, a_name: la, b_name: lb, rows, changed: rows.filter(r => r.changed).length, total: schema.length });
          return;
        }
        case 'export': {
          const [label, params] = resolve(robot, m.id || m.name || '@robot');
          ok(a, { data: { format: 'perceptx-params', version: 1, robot, name: label, t: iso(), params }, filename: `${robot}-params-${slug(label)}.json` }); return;
        }
        case 'import': {
          let d = m.data; if (typeof d === 'string') d = JSON.parse(d);
          if (d?.robot && d.robot !== robot && !m.force) throw new Error(`that file is for ${d.robot}, not ${robot} (import with force to keep the matching params)`);
          const raw = d?.params && typeof d.params === 'object' ? d.params : d;
          const known = new Set(ctx.schema(robot).map(p => p.name));
          const skipped = Object.keys(raw || {}).filter(k => !known.has(k) && !['format', 'version', 'robot', 'name', 't', 'source', 'note'].includes(k));
          const snap = add(robot, String(m.name || d?.name || 'imported'), raw, 'import');
          if (!snap.count) throw new Error(`no ${robot} params in that file`);
          ok(a, { snapshot: snap, skipped }); emitSnaps(robot); return;
        }
        case 'apply_result': {
          const j = ctx.history(robot).find(x => x.job_id === m.job_id);
          const p = j && (j.params || j.result?.params || j.result?.gains);
          if (!p) throw new Error(`job ${m.job_id} has no params to apply`);
          const label = `${j.kind} ${j.job_id}`;
          const backup = m.backup === false ? null : add(robot, `before ${label}`, ctx.params(), 'restore_backup');
          const [applied, skipped] = applyParams(p);
          const snapshot = m.snapshot === false ? null : add(robot, label, p, 'training');
          ok(a, { job: label, applied, skipped, params: p, backup, snapshot, saved: false }); emitSnaps(robot); return;
        }
        default: throw new Error(`unknown tune action '${a}'`);
      }
    } catch (e) { err(a, e.message); }
  }

  return {
    checks,
    handle(m) {
      if (m.type === 'action' && typeof m.name === 'string') { action(m); return true; }
      if (m.type === 'tune') { tune(m); return true; }
      if (m.type === 'param_save') add(ctx.active(), 'param save', ctx.params(), 'param_save');   // Studio keeps one per PARAM_SAVE (falls through)
      return false;
    },
  };
}
