// Tune page tools (W4): parameter snapshots (save, restore, delete, compare, export / import JSON) and
// "apply a training result" (preview the diff, then apply). Contract: protocol/STUDIO_API.md "Tune".
//   UI → `tune {action: snapshots|save|restore|delete|diff|export|import|apply_result, …}`
//   server → `tune_snapshots {snapshots: [{id, name, t, source, note, count}]}`,
//            `tune_diff {a, b, a_name, b_name, rows: [{name, unit, group, a, b, delta, changed}], changed, total}`,
//            `tune_result {action, ok, error?, …}` (export: {data, filename})
import { h, replace, timeAgo, toast } from '../ui.js';
import { icon } from '../icons.js';
import { store, bus } from '../store.js';
import { send } from '../ws.js';
import { human, jobSummary } from '../views/common.js';

const SVG = (paths) => { const s = icon('plus'); s.innerHTML = paths; return s; };
const ico = {
  download: () => SVG('<path d="M10 3.5v9"/><path d="m6.5 9 3.5 3.5L13.5 9"/><path d="M4 15.5h12"/>'),
  upload: () => SVG('<path d="M10 12.5v-9"/><path d="M6.5 7 10 3.5 13.5 7"/><path d="M4 15.5h12"/>'),
  compare: () => SVG('<path d="M7 4v12M13 4v12"/><path d="M3.5 7.5 7 4l3.5 3.5"/><path d="M9.5 12.5 13 16l3.5-3.5"/>'),
};

const decimals = (step) => { const s = String(step); return s.includes('.') ? s.split('.')[1].length : 0; };
export const fmtVal = (p, v) => (v == null || !Number.isFinite(Number(v))) ? '—' : Number(v).toFixed(p ? Math.min(4, Number.isInteger(Number(v)) ? 0 : Math.max(decimals(p.step), 1)) : 3);
const same = (p, a, b) => a != null && b != null && Math.abs(Number(a) - Number(b)) <= (p?.step ?? 1e-6) / 2;
const errText = (m, fallback) => m.error || m.reason || fallback;
const SOURCE = { save: 'saved here', param_save: 'saved to flash', import: 'imported', training: 'from training', restore_backup: 'backup' };
const countOf = (x) => Array.isArray(x) ? x.length : typeof x === 'number' ? x : null;
const tOf = (s) => (s.t || s.created) ? Date.parse(s.t || s.created) / 1000 : null;

// per-robot snapshot lists and the last server diff, shared by every Tune view instance
const snaps = new Map();       // robot -> {items, loaded}
let lastDiff = null;
store.set('tuneRev', 0);
let rev = 0;
const bumpRev = () => store.set('tuneRev', ++rev);
bus.on('tune_snapshots', (m) => { snaps.set(m.robot || store.get('robotId'), { items: m.snapshots || m.items || [], loaded: true }); bumpRev(); });
bus.on('tune_diff', (m) => { lastDiff = { ...m, robot: m.robot || store.get('robotId') }; bumpRev(); });
const pendingResult = new Map(); // action -> callback
bus.on('tune_result', (m) => {
  const cb = pendingResult.get(m.action); pendingResult.delete(m.action);
  if (cb) cb(m); else if (!m.ok) toast(errText(m, `${human(m.action)} failed`), { tone: 'danger' });
});
function ask(msg, cb) { if (cb) pendingResult.set(msg.action, cb); send({ type: 'tune', ...msg }); }

/** Params a training history entry would set: `params` (Studio), else `result.params` / `result.gains`. */
export function paramsOfJob(j, rows) {
  const p = j.params || j.result?.params || j.result?.gains;
  if (p && typeof p === 'object') {
    const names = new Set(rows.map(r => r.name));
    const out = Object.fromEntries(Object.entries(p).filter(([k, v]) => typeof v === 'number' && names.has(k)));
    return Object.keys(out).length ? out : null;
  }
  return null;
}

function download(name, obj) {
  const blob = new Blob([JSON.stringify(obj, null, 2) + '\n'], { type: 'application/json' });
  const a = h('a', { href: URL.createObjectURL(blob), download: name });
  document.body.append(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}

/** Diff table: rows {p, a, b} with highlighting. `cols` = [labelA, labelB]. */
function diffTable(rows, cols, { onlyDiff }) {
  const shown = onlyDiff ? rows.filter(r => !same(r.p, r.a, r.b)) : rows;
  if (!shown.length) return h('div.tt-same', icon('check'), h('span', 'Identical: every parameter matches.'));
  return h('table.table.tt-diff',
    h('thead', h('tr', h('th', 'Parameter'), h('th.r', cols[0]), h('th.r', cols[1]), h('th.r', 'Change'), h('th.r', 'Default'))),
    h('tbody', shown.map(({ p, a, b }) => {
      const diff = !same(p, a, b);
      const d = Number(b) - Number(a);
      const dTxt = diff && a != null && b != null && Number.isFinite(d) ? `${d > 0 ? '+' : '−'}${fmtVal(p, Math.abs(d))}` : '';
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
  const rowByName = () => new Map(getRows().map(r => [r.name, r]));

  // ---------------------------------------------------------------- snapshots
  const nameIn = h('input.field.tt-name', { type: 'text', placeholder: 'Name this snapshot', 'aria-label': 'Snapshot name', maxlength: '60' });
  const saveBtn = h('button.btn', { onclick: save }, icon('plus'), 'Save snapshot');
  nameIn.addEventListener('keydown', (e) => { if (e.key === 'Enter') save(); });
  function save() {
    const name = nameIn.value.trim();
    saveBtn.disabled = true;
    ask({ action: 'save', name }, (m) => {
      saveBtn.disabled = false;
      if (m.ok) { nameIn.value = ''; toast(`Saved snapshot "${m.snapshot?.name || name}"`, { icon: icon('check') }); }
      else toast(errText(m, 'Could not save the snapshot'), { tone: 'danger' });
    });
    setTimeout(() => { saveBtn.disabled = false; }, 4000);
  }

  function exportRef(ref) {
    ask({ action: 'export', ...(ref.startsWith('@') ? { name: ref } : { id: ref }) }, (m) => {
      if (m.ok && m.data) download(m.filename || `${robot}-params.json`, m.data);
      else toast(errText(m, 'Could not export'), { tone: 'danger' });
    });
  }

  const fileIn = h('input', { type: 'file', accept: 'application/json,.json', hidden: true });
  fileIn.addEventListener('change', async () => {
    const f = fileIn.files?.[0]; fileIn.value = '';
    if (!f) return;
    let data;
    try { data = JSON.parse(await f.text()); } catch { toast(`${f.name} is not JSON`, { tone: 'danger' }); return; }
    const name = String(data.name || f.name.replace(/\.json$/i, '')).slice(0, 60);
    ask({ action: 'import', name, data }, (m) => {
      if (m.ok) toast(`Imported "${m.snapshot?.name || name}"${countOf(m.skipped) ? ` · ${countOf(m.skipped)} unknown skipped` : ''}`, { icon: icon('check') });
      else toast(errText(m, `Could not import ${f.name}`), { tone: 'danger' });
    });
  });
  const importBtn = h('button.btn.btn-quiet.btn-sm', { onclick: () => fileIn.click(), title: 'Import a snapshot from a JSON file' }, ico.upload(), 'Import');
  const exportNow = h('button.btn.btn-quiet.btn-sm', { title: 'Download the values on the robot now as JSON', onclick: () => exportRef('@robot') }, ico.download(), 'Export robot');

  const list = h('ul.tt-list.scroll-y', { role: 'list' });

  // compare
  const SRC = { '@robot': 'Robot now', '@saved': 'Saved to flash', '@default': 'Defaults' };
  const selA = h('select.field.tt-sel', { 'aria-label': 'Compare' });
  const selB = h('select.field.tt-sel', { 'aria-label': 'With' });
  const cmpBtn = h('button.btn.btn-sm', { onclick: () => openCompare(selA.value, selB.value) }, ico.compare(), 'Compare');
  let cmp = null; // {a, b, onlyDiff}
  const cmpWrap = h('div.tt-compare', { hidden: true });
  const listWrap = h('div.tt-listwrap', list,
    h('div.tt-cmpbar', h('span.faint', 'Compare'), selA, h('span.faint', 'with'), selB, cmpBtn));
  const label = (k) => SRC[k] || state().items.find(x => x.id === k)?.name || k;

  function localParams(k) {
    if (k === '@robot') return params();
    if (k === '@default') return Object.fromEntries(getRows().map(r => [r.name, r.default]));
    return null;
  }
  function openCompare(a, b) {
    if (!a || !b) return;
    cmp = { a, b, onlyDiff: true };
    lastDiff = null;
    ask({ action: 'diff', a, b, all: true }, (m) => { if (!m.ok) { toast(errText(m, 'Could not compare'), { tone: 'danger' }); } });
    onCompare?.(true);
    renderCompare();
  }
  function closeCompare() { cmp = null; onCompare?.(false); renderSnaps(); }

  function renderCompare() {
    if (!cmp) { cmpWrap.hidden = true; listWrap.hidden = false; return; }
    cmpWrap.hidden = false; listWrap.hidden = true;
    const byName = rowByName();
    let table = null;
    const sd = lastDiff && lastDiff.robot === robot && lastDiff.a === cmp.a && lastDiff.b === cmp.b ? lastDiff : null;
    if (sd) {
      table = (sd.rows || []).map(r => ({ p: byName.get(r.name) || { name: r.name, label: human(r.name), unit: r.unit, step: 1e-6, default: null }, a: r.a, b: r.b }));
    } else {
      const A = localParams(cmp.a), B = localParams(cmp.b);
      if (A && B) table = getRows().map(p => ({ p, a: A[p.name], b: B[p.name] }));
    }
    const n = table ? table.filter(r => !same(r.p, r.a, r.b)).length : 0;
    const only = h('button.switch', { role: 'switch', 'aria-checked': String(cmp.onlyDiff), onclick: () => { cmp.onlyDiff = !cmp.onlyDiff; renderCompare(); } }, h('span.track'), 'Only differences');
    const snapA = !SRC[cmp.a], snapB = !SRC[cmp.b];
    replace(cmpWrap,
      h('div.tt-cmphead',
        h('div.tt-cmptitle', h('strong', sd?.a_name && !SRC[sd.a_name] ? sd.a_name : label(cmp.a)), h('span.faint', 'vs'), h('strong', sd?.b_name && !SRC[sd.b_name] ? sd.b_name : label(cmp.b))),
        h('button.btn.btn-quiet.btn-icon.btn-sm', { onclick: closeCompare, 'aria-label': 'Close comparison', title: 'Close' }, icon('x'))),
      h('div.tt-cmpmeta', table ? h('span.tag' + (n ? '.ember' : '.ok'), n ? `${n} differ` : 'Identical') : h('span.faint', 'Comparing…'), h('span.tt-spacer'), only),
      h('div.tt-cmpbody.scroll-y', table ? diffTable(table, [label(cmp.a), label(cmp.b)], cmp) : null),
      h('div.tt-cmpfoot',
        snapA ? h('button.btn.btn-sm', { onclick: () => restore(cmp.a) }, icon('reset'), `Restore ${label(cmp.a)}`) : null,
        snapB ? h('button.btn.btn-sm', { onclick: () => restore(cmp.b) }, icon('reset'), `Restore ${label(cmp.b)}`) : null));
  }

  function restore(id) {
    const name = label(id);
    ask({ action: 'restore', id }, (m) => {
      if (m.ok) toast(`Restored "${m.name || name}": ${countOf(m.applied) ?? 'all'} params set. Not saved to flash yet.`, { icon: icon('check') });
      else toast(errText(m, `Could not restore "${name}"`), { tone: 'danger' });
    });
  }
  let armedDelete = null;
  function remove(it, btn) {
    if (armedDelete !== it.id) {
      armedDelete = it.id; btn.classList.add('is-armed'); btn.title = 'Click again to delete';
      setTimeout(() => { if (armedDelete === it.id) { armedDelete = null; btn.classList.remove('is-armed'); btn.title = 'Delete'; } }, 3000);
      return;
    }
    armedDelete = null;
    ask({ action: 'delete', id: it.id }, (m) => {
      if (m.ok) toast(`Deleted "${m.name || it.name}"`); else toast(errText(m, 'Could not delete'), { tone: 'danger' });
    });
  }

  function renderSnaps() {
    const st = state();
    const items = [...st.items].sort((a, b) => (tOf(b) || 0) - (tOf(a) || 0));
    if (!items.length) {
      replace(list, h('li.tt-empty', h('strong', st.loaded ? 'No snapshots yet' : 'Loading snapshots…'),
        h('p.faint', `Save the values on ${D().name || 'the robot'} now and you can come back to them, compare runs, or share them as a file. Saving to flash keeps one automatically.`)));
    } else {
      replace(list, items.map(it => {
        const t = tOf(it);
        const del = h('button.btn.btn-quiet.btn-icon.btn-sm.tt-del', { title: 'Delete', 'aria-label': `Delete ${it.name}`, onclick: () => remove(it, del) }, icon('trash'));
        return h('li.tt-item',
          h('div.tt-item-main',
            h('strong.tt-item-name', it.name),
            h('span.tt-item-meta', [t ? timeAgo(t) : '', SOURCE[it.source] || it.source, it.count != null ? `${it.count} params` : ''].filter(Boolean).join(' · '))),
          h('div.tt-item-actions',
            h('button.btn.btn-sm', { onclick: () => restore(it.id), title: 'Set these values on the robot' }, 'Restore'),
            h('button.btn.btn-quiet.btn-icon.btn-sm', { onclick: () => openCompare(it.id, '@robot'), title: 'Compare with the robot', 'aria-label': `Compare ${it.name} with the robot` }, ico.compare()),
            h('button.btn.btn-quiet.btn-icon.btn-sm', { title: 'Export as JSON', 'aria-label': `Export ${it.name}`, onclick: () => exportRef(it.id) }, ico.download()),
            del));
      }));
    }
    const opts = [...items.map(x => x.id), '@robot', '@saved', '@default'];
    const fill = (sel, pref) => {
      const v = sel.value;
      replace(sel, opts.map(k => h('option', { value: k }, label(k))));
      sel.value = opts.includes(v) ? v : pref;
    };
    fill(selA, items[0]?.id || '@saved'); fill(selB, '@robot');
    if (selA.value === selB.value) selB.value = '@default';
    renderCompare();
  }

  const snapEl = h('div.tt-pane.tt-snaps',
    h('div.tt-saverow', nameIn, saveBtn),
    listWrap, cmpWrap,
    h('div.tt-filebar', importBtn, exportNow, fileIn));

  // ---------------------------------------------------------------- training results
  const trList = h('ul.tt-list.tt-runs.scroll-y', { role: 'list' });
  const trPreview = h('div.tt-preview');
  let pick = null;
  const jobTime = (j) => j.t || (j.finished_at ? Date.parse(j.finished_at) / 1000 : null);
  function runs() {
    const rows = getRows();
    const hist = D().training?.history || [];
    const live = Object.values(store.get('train') || {}).filter(j => j.robot === robot && j.status === 'done' && !hist.some(x => x.job_id === j.job_id));
    return [...live, ...hist]
      .map(j => ({ j, p: paramsOfJob(j, rows) }))
      .filter(x => x.p)
      .sort((a, b) => (jobTime(b.j) || 0) - (jobTime(a.j) || 0))
      .slice(0, 12);
  }
  const jobTitle = (kind) => (D().training?.jobs || []).find(x => x.kind === kind)?.title || human(kind);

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
        if (m.ok) toast(`Applied ${countOf(m.applied) ?? n} values from ${jobTitle(sel.j.kind).toLowerCase()}${m.backup ? `; the old ones are in "${m.backup.name}"` : ''}. Save to robot to keep them.`, { icon: icon('check'), ms: 4200 });
        else { apply.disabled = false; toast(errText(m, 'Could not apply that result'), { tone: 'danger' }); }
      });
    } }, icon('play'), n ? `Apply ${n} change${n === 1 ? '' : 's'}` : 'Applied');
    replace(trPreview,
      h('div.tt-cmpbody.scroll-y', diffTable(table, ['Robot now', 'Result'], { onlyDiff: false })),
      h('div.tt-cmpfoot', h('span.faint.tt-applynote', 'Applies live and keeps a backup snapshot. Flash is untouched until you save.'), apply));
  }
  const trainEl = h('div.tt-pane.tt-train', trList, trPreview);

  // ---------------------------------------------------------------- wiring
  function refresh() { renderSnaps(); renderRuns(); }
  ws.on('tuneRev', refresh);
  let pt = 0;
  const soon = () => { clearTimeout(pt); pt = setTimeout(() => {
    if (!ws.active()) return;
    if (cmp && (cmp.a === '@robot' || cmp.b === '@robot')) send({ type: 'tune', action: 'diff', a: cmp.a, b: cmp.b, all: true });
    refresh();
  }, 150); };
  ws.on('params', soon);
  ws.on('saved', soon);
  ws.on('train', soon);
  ws.on('descRev', soon);
  ws.on('robotId', request);
  ws.on('link', (l) => { if (l?.connected) request(); });
  if (ws.active()) request();
  refresh();
  return { snapEl, trainEl, refresh, request, closeCompare, comparing: () => !!cmp, openCompare };
}
