// Tune page tools (W4): parameter snapshots (save, restore, compare, export / import JSON) and
// "apply a training result" (preview the diff, then apply).
//   UI → `tune {action: snapshots|save|restore|diff|export|import|apply_result, name?, data?, job_id?}`
//   server → `tune_snapshots {items: [{name, created, params}]}`, `tune_diff {against, rows: [{name, a, b, default}]}`,
//            `tune_result {action, ok, reason?}`
// Comparisons are computed here from the snapshot params straight away; a `tune_diff` from Studio
// replaces them when it arrives (it is authoritative for values the UI has not seen).
import { h, replace, setText, timeAgo, toast } from '../ui.js';
import { icon } from '../icons.js';
import { store, bus } from '../store.js';
import { send } from '../ws.js';
import { human, jobSummary } from '../views/common.js';

const SVG = (paths) => {
  const s = icon('plus'); s.innerHTML = paths; return s;
};
const ico = {
  download: () => SVG('<path d="M10 3.5v9"/><path d="m6.5 9 3.5 3.5L13.5 9"/><path d="M4 15.5h12"/>'),
  upload: () => SVG('<path d="M10 12.5v-9"/><path d="M6.5 7 10 3.5 13.5 7"/><path d="M4 15.5h12"/>'),
  compare: () => SVG('<path d="M7 4v12M13 4v12"/><path d="M3.5 7.5 7 4l3.5 3.5"/><path d="M9.5 12.5 13 16l3.5-3.5"/>'),
};

const decimals = (step) => { const s = String(step); return s.includes('.') ? s.split('.')[1].length : 0; };
export const fmtVal = (p, v) => (v == null || !Number.isFinite(Number(v))) ? '—' : Number(v).toFixed(p ? Math.min(4, Math.max(decimals(p.step), Number.isInteger(Number(v)) ? 0 : decimals(p.step))) : 3);
const same = (p, a, b) => a != null && b != null && Math.abs(Number(a) - Number(b)) <= (p?.step ?? 1e-6) / 2;

// per-robot snapshot lists and the last server diff, shared by every Tune view instance
const snaps = new Map();       // robot -> {items, loaded}
let lastDiff = null;
store.set('tuneRev', 0);
let rev = 0;
const bumpRev = () => store.set('tuneRev', ++rev);
bus.on('tune_snapshots', (m) => { snaps.set(m.robot || store.get('robotId'), { items: m.items || [], loaded: true }); bumpRev(); });
bus.on('tune_diff', (m) => { lastDiff = { ...m, robot: m.robot || store.get('robotId') }; bumpRev(); });
const pendingResult = new Map(); // action -> callback
bus.on('tune_result', (m) => {
  const cb = pendingResult.get(m.action); pendingResult.delete(m.action);
  if (cb) cb(m); else if (!m.ok) toast(m.reason || `${human(m.action)} failed`, { tone: 'danger' });
});
function ask(msg, cb) { if (cb) pendingResult.set(msg.action, cb); send({ type: 'tune', ...msg }); }

/** Params a training history entry would set: explicit `params`, else `result.params` / `result.gains`, else result keys that are param names. */
export function paramsOfJob(j, rows) {
  const p = j.params || j.result?.params || j.result?.gains;
  if (p && typeof p === 'object') return Object.fromEntries(Object.entries(p).filter(([, v]) => typeof v === 'number'));
  if (!j.result) return null;
  const names = new Set(rows.map(r => r.name));
  const picked = Object.fromEntries(Object.entries(j.result).filter(([k, v]) => names.has(k) && typeof v === 'number'));
  return Object.keys(picked).length ? picked : null;
}

function download(name, obj) {
  const blob = new Blob([JSON.stringify(obj, null, 2) + '\n'], { type: 'application/json' });
  const a = h('a', { href: URL.createObjectURL(blob), download: name });
  document.body.append(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}
const fileSlug = (s) => String(s).toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-|-$/g, '') || 'snapshot';

/** Diff table: rows {p, a, b} with highlighting. `cols` = [labelA, labelB]. */
function diffTable(rows, cols, { onlyDiff }) {
  const shown = onlyDiff ? rows.filter(r => !same(r.p, r.a, r.b)) : rows;
  if (!shown.length) return h('div.tt-same', icon('check'), h('span', 'Identical: every parameter matches.'));
  return h('table.table.tt-diff',
    h('thead', h('tr', h('th', 'Parameter'), h('th.r', cols[0]), h('th.r', cols[1]), h('th.r', 'Change'), h('th.r', 'Default'))),
    h('tbody', shown.map(({ p, a, b }) => {
      const diff = !same(p, a, b);
      const d = (Number(b) - Number(a));
      const dTxt = diff && Number.isFinite(d) ? `${d > 0 ? '+' : '−'}${fmtVal(p, Math.abs(d))}` : '';
      return h('tr' + (diff ? '.is-diff' : ''),
        h('td', h('span.tt-pname', p.label || p.name), p.unit ? h('span.tt-unit', p.unit) : null),
        h('td.r.num' + (same(p, a, p.default) ? '.is-def' : ''), fmtVal(p, a)),
        h('td.r.num.tt-b' + (same(p, b, p.default) ? '.is-def' : ''), fmtVal(p, b)),
        h('td.r.num.tt-delta', dTxt),
        h('td.r.num.faint', fmtVal(p, p.default)));
    })));
}

export function tuneTools(ws, { rows: getRows, onCompare }) {
  const robot = ws.id;
  const D = () => ws.desc() || {};
  const params = () => store.get('params') || {};
  const state = () => snaps.get(robot) || { items: [], loaded: false };
  const request = () => send({ type: 'tune', action: 'snapshots' });

  // ---------------------------------------------------------------- snapshots
  const nameIn = h('input.field.tt-name', { type: 'text', placeholder: 'Name this snapshot', 'aria-label': 'Snapshot name', maxlength: '60' });
  const saveBtn = h('button.btn', { onclick: save }, icon('plus'), 'Save snapshot');
  nameIn.addEventListener('keydown', (e) => { if (e.key === 'Enter') save(); });
  function defaultName() {
    const d = new Date();
    return `${D().name || robot} ${d.toLocaleDateString(undefined, { day: 'numeric', month: 'short' })} ${d.toTimeString().slice(0, 5)}`;
  }
  function save() {
    const name = nameIn.value.trim() || defaultName();
    const exists = state().items.some(x => x.name === name);
    saveBtn.disabled = true;
    ask({ action: 'save', name }, (m) => {
      saveBtn.disabled = false;
      if (m.ok) { nameIn.value = ''; toast(exists ? `Replaced snapshot "${name}"` : `Saved snapshot "${name}"`, { icon: icon('check') }); }
      else toast(m.reason || 'Could not save the snapshot', { tone: 'danger' });
    });
    setTimeout(() => { saveBtn.disabled = false; }, 4000);
  }

  const fileIn = h('input', { type: 'file', accept: 'application/json,.json', hidden: true });
  fileIn.addEventListener('change', async () => {
    const f = fileIn.files?.[0]; fileIn.value = '';
    if (!f) return;
    let data;
    try { data = JSON.parse(await f.text()); } catch { toast(`${f.name} is not JSON`, { tone: 'danger' }); return; }
    const sets = Array.isArray(data.items) ? data.items : [data];
    const rows = getRows(), byName = new Map(rows.map(r => [r.name, r]));
    let unknown = 0, clamped = 0, sent = 0;
    for (const s of sets) {
      const raw = s.params && typeof s.params === 'object' ? s.params : s;
      const clean = {};
      for (const [k, v] of Object.entries(raw)) {
        const p = byName.get(k);
        if (!p) { if (typeof v === 'number') unknown++; continue; }
        const n = Number(v); if (!Number.isFinite(n)) continue;
        const c = Math.max(p.min, Math.min(p.max, n)); if (c !== n) clamped++;
        clean[k] = c;
      }
      if (!Object.keys(clean).length) continue;
      const name = String(s.name || f.name.replace(/\.json$/i, '')).slice(0, 60);
      ask({ action: 'import', name, data: { name, robot: s.robot || data.robot || robot, params: clean } });
      sent++;
    }
    if (!sent) { toast(`${f.name} has no ${D().name || robot} parameters`, { tone: 'danger' }); return; }
    if (data.robot && data.robot !== robot) toast(`Imported from a ${data.robot} file: only matching parameters kept`);
    else toast(`Imported ${sent === 1 ? 'snapshot' : `${sent} snapshots`}${unknown ? ` · ${unknown} unknown skipped` : ''}${clamped ? ` · ${clamped} clamped to range` : ''}`, { icon: icon('check') });
  });
  const importBtn = h('button.btn.btn-quiet.btn-sm', { onclick: () => fileIn.click(), title: 'Import a snapshot from a JSON file' }, ico.upload(), 'Import');

  const list = h('ul.tt-list.scroll-y', { role: 'list' });

  // compare state
  const SRC = { '@robot': 'Robot now', '@saved': 'Saved on robot', '@default': 'Defaults' };
  const selA = h('select.field.tt-sel', { 'aria-label': 'Compare' });
  const selB = h('select.field.tt-sel', { 'aria-label': 'With' });
  const cmpBtn = h('button.btn.btn-sm', { onclick: () => openCompare(selA.value, selB.value) }, ico.compare(), 'Compare');
  let cmp = null; // {a, b, onlyDiff}
  const cmpWrap = h('div.tt-compare');
  const listWrap = h('div.tt-listwrap', list,
    h('div.tt-cmpbar', h('span.faint', 'Compare'), selA, h('span.faint', 'with'), selB, cmpBtn));

  function sourceParams(k) {
    if (k === '@robot') return params();
    if (k === '@saved') return store.get('saved') || {};
    if (k === '@default') return Object.fromEntries(getRows().map(r => [r.name, r.default]));
    return state().items.find(x => x.name === k)?.params || null;
  }
  const label = (k) => SRC[k] || k;

  function openCompare(a, b) {
    if (!a || !b) return;
    cmp = { a, b, onlyDiff: true };
    lastDiff = null;
    if (!SRC[a] || b === '@robot') ask({ action: 'diff', name: a, against: b, data: { against: b } });
    onCompare?.(true);
    renderCompare();
  }
  function closeCompare() { cmp = null; onCompare?.(false); renderSnaps(); }

  function renderCompare() {
    if (!cmp) { cmpWrap.hidden = true; listWrap.hidden = false; return; }
    cmpWrap.hidden = false; listWrap.hidden = true;
    const rows = getRows();
    const A = sourceParams(cmp.a) || {}, B = sourceParams(cmp.b) || {};
    let table = rows.map(p => ({ p, a: A[p.name], b: B[p.name] }));
    const sd = lastDiff && lastDiff.robot === robot && (lastDiff.name == null || lastDiff.name === cmp.a) && (lastDiff.against == null || lastDiff.against === cmp.b) ? lastDiff : null;
    if (sd?.rows?.length) {
      const byName = new Map(rows.map(r => [r.name, r]));
      table = sd.rows.map(r => ({ p: byName.get(r.name) || { name: r.name, label: human(r.name), step: 0.001, default: r.default }, a: r.a, b: r.b }));
    }
    const n = table.filter(r => !same(r.p, r.a, r.b)).length;
    const only = h('button.switch', { role: 'switch', 'aria-checked': String(cmp.onlyDiff), onclick: () => { cmp.onlyDiff = !cmp.onlyDiff; renderCompare(); } }, h('span.track'), 'Only differences');
    replace(cmpWrap,
      h('div.tt-cmphead',
        h('div.tt-cmptitle', h('strong', label(cmp.a)), h('span.faint', 'vs'), h('strong', label(cmp.b))),
        h('button.btn.btn-quiet.btn-icon.btn-sm', { onclick: closeCompare, 'aria-label': 'Close comparison', title: 'Close' }, icon('x'))),
      h('div.tt-cmpmeta', h('span.tag' + (n ? '.ember' : '.ok'), n ? `${n} differ` : 'Identical'), h('span.tt-spacer'), only),
      h('div.tt-cmpbody.scroll-y', diffTable(table, [label(cmp.a), label(cmp.b)], cmp)),
      h('div.tt-cmpfoot',
        !SRC[cmp.a] ? h('button.btn.btn-sm', { onclick: () => restore(cmp.a) }, icon('reset'), `Restore ${cmp.a}`) : null,
        !SRC[cmp.b] ? h('button.btn.btn-sm', { onclick: () => restore(cmp.b) }, icon('reset'), `Restore ${cmp.b}`) : null));
  }

  function restore(name) {
    ask({ action: 'restore', name }, (m) => {
      if (m.ok) toast(`Restored "${name}" on ${D().name || robot}. Not saved to flash yet.`, { icon: icon('check') });
      else toast(m.reason || `Could not restore "${name}"`, { tone: 'danger' });
    });
  }

  function renderSnaps() {
    const st = state(), rows = getRows(), cur = params();
    const items = [...st.items].sort((a, b) => String(b.created || '').localeCompare(String(a.created || '')));
    if (!items.length) {
      replace(list, h('li.tt-empty', h('strong', st.loaded ? 'No snapshots yet' : 'Loading snapshots…'),
        h('p.faint', `Save the values on ${D().name || 'the robot'} now and you can come back to them, compare runs, or share them as a file.`)));
    } else {
      replace(list, items.map(it => {
        const n = rows.filter(p => it.params?.[p.name] != null && cur[p.name] != null && !same(p, it.params[p.name], cur[p.name])).length;
        return h('li.tt-item',
          h('div.tt-item-main',
            h('strong.tt-item-name', it.name),
            h('span.tt-item-meta', it.created ? timeAgo(Date.parse(it.created) / 1000) : '', ' · ', n ? h('span.tt-differ', `${n} differ from robot`) : 'matches robot')),
          h('div.tt-item-actions',
            h('button.btn.btn-sm', { onclick: () => restore(it.name), disabled: !n, title: n ? `Set these ${n} values on the robot` : 'Already on the robot' }, 'Restore'),
            h('button.btn.btn-quiet.btn-icon.btn-sm', { onclick: () => openCompare(it.name, '@robot'), title: 'Compare with the robot', 'aria-label': `Compare ${it.name} with the robot` }, ico.compare()),
            h('button.btn.btn-quiet.btn-icon.btn-sm', { title: 'Export as JSON', 'aria-label': `Export ${it.name}`, onclick: () => {
              download(`${robot}_${fileSlug(it.name)}.json`, { format: 'perceptx-tune/1', robot, name: it.name, created: it.created, params: it.params });
              send({ type: 'tune', action: 'export', name: it.name });
            } }, ico.download())));
      }));
    }
    // compare pickers
    const opts = [...items.map(x => x.name), '@robot', '@saved', '@default'];
    const fill = (sel, pref) => {
      const v = sel.value;
      replace(sel, opts.map(k => h('option', { value: k }, label(k))));
      sel.value = opts.includes(v) ? v : pref;
    };
    fill(selA, items[0]?.name || '@saved'); fill(selB, '@robot');
    if (selA.value === selB.value) selB.value = '@default';
    renderCompare();
  }

  const exportNow = h('button.btn.btn-quiet.btn-sm', { title: 'Download the values on the robot now as JSON', onclick: () => {
    download(`${robot}_${fileSlug(defaultName())}.json`, { format: 'perceptx-tune/1', robot, name: defaultName(), created: new Date().toISOString(), params: { ...params() } });
  } }, ico.download(), 'Export robot');

  const snapEl = h('div.tt-pane.tt-snaps',
    h('div.tt-saverow', nameIn, saveBtn),
    listWrap, cmpWrap,
    h('div.tt-filebar', importBtn, exportNow, fileIn));

  // ---------------------------------------------------------------- training results
  const trList = h('ul.tt-list.tt-runs.scroll-y', { role: 'list' });
  const trPreview = h('div.tt-preview');
  let pick = null;
  function runs() {
    const rows = getRows();
    const hist = D().training?.history || [];
    const live = Object.values(store.get('train') || {}).filter(j => j.robot === robot && j.status === 'done' && !hist.some(x => x.job_id === j.job_id));
    return [...live, ...hist]
      .map(j => ({ j, p: paramsOfJob(j, rows) }))
      .filter(x => x.p)
      .sort((a, b) => (b.j.t || Date.parse(b.j.finished_at || 0) / 1000 || 0) - (a.j.t || Date.parse(a.j.finished_at || 0) / 1000 || 0))
      .slice(0, 12);
  }
  const jobTitle = (kind) => (D().training?.jobs || []).find(x => x.kind === kind)?.title || human(kind);
  const jobTime = (j) => j.t || (j.finished_at ? Date.parse(j.finished_at) / 1000 : null);

  function renderRuns() {
    const rs = runs(), rows = getRows(), cur = params();
    if (!rs.length) {
      replace(trList, h('li.tt-empty', h('strong', 'No results with parameters yet'),
        h('p.faint', (D().training?.jobs || []).length
          ? `Runs that tune ${D().name || 'this robot'} (a gain or gait search) appear here once they finish. Evaluations only report scores.`
          : 'This robot has no training jobs.')));
      replace(trPreview); pick = null; return;
    }
    if (!pick || !rs.some(x => x.j.job_id === pick)) pick = rs[0].j.job_id;
    replace(trList, rs.map(({ j, p }) => {
      const n = rows.filter(r => p[r.name] != null && !same(r, p[r.name], cur[r.name])).length;
      const t = jobTime(j);
      return h('li',
        h('button.tt-run' + (j.job_id === pick ? '.is-sel' : ''), { 'aria-pressed': String(j.job_id === pick), onclick: () => { pick = j.job_id; renderRuns(); } },
          h('span.tt-run-top', h('strong', jobTitle(j.kind)), h('span.faint', t ? timeAgo(t) : '')),
          h('span.tt-run-sum', j.summary || jobSummary(j)),
          h('span.tt-run-n' + (n ? '.has' : ''), n ? `${n} change${n === 1 ? '' : 's'}` : 'Already applied')));
    }));
    const sel = rs.find(x => x.j.job_id === pick);
    const table = rows.filter(r => sel.p[r.name] != null).map(r => ({ p: r, a: cur[r.name], b: sel.p[r.name] }));
    const n = table.filter(r => !same(r.p, r.a, r.b)).length;
    const apply = h('button.btn.btn-primary', { disabled: !n, onclick: () => {
      apply.disabled = true;
      ask({ action: 'apply_result', job_id: sel.j.job_id }, (m) => {
        if (m.ok) toast(`Applied ${jobTitle(sel.j.kind).toLowerCase()} result. Save to robot to keep it.`, { icon: icon('check') });
        else { apply.disabled = false; toast(m.reason || 'Could not apply that result', { tone: 'danger' }); }
      });
    } }, icon('play'), n ? `Apply ${n} change${n === 1 ? '' : 's'}` : 'Applied');
    replace(trPreview,
      h('div.tt-cmpbody.scroll-y', diffTable(table, ['Robot now', 'Result'], { onlyDiff: false })),
      h('div.tt-cmpfoot', h('span.faint.tt-applynote', 'Applies live. Nothing is written to flash until you save.'), apply));
  }
  const trainEl = h('div.tt-pane.tt-train', trList, trPreview);

  // ---------------------------------------------------------------- wiring
  function refresh() { renderSnaps(); renderRuns(); }
  ws.on('tuneRev', refresh);
  let pt = 0;
  const soon = () => { clearTimeout(pt); pt = setTimeout(() => { if (ws.active()) refresh(); }, 120); };
  ws.on('params', soon);
  ws.on('saved', soon);
  ws.on('train', soon);
  ws.on('descRev', soon);
  ws.on('robotId', request);
  if (ws.active()) request();
  refresh();
  return { snapEl, trainEl, refresh, request, closeCompare, comparing: () => !!cmp, openCompare };
}
