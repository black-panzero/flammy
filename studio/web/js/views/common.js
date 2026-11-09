// Small helpers shared by the workspace pages.
import { h } from '../ui.js';

const ACRO = { cem: 'CEM', lqr: 'LQR', imu: 'IMU', pid: 'PID', bom: 'BOM', mcu: 'MCU', com: 'CoM' };
export const human = (s) => String(s ?? '').replace(/_/g, ' ').replace(/\b(cem|lqr|imu|pid|bom|mcu)\b/gi, (w) => ACRO[w.toLowerCase()]).replace(/^./, c => c.toUpperCase());
export const navigate = (robot, page) => { location.hash = `#/${robot}/${page}`; };

/** Page header: title, one line of context, optional actions on the right. */
export function pageHead(title, sub, ...actions) {
  const subEl = h('p.muted', sub || '');
  const el = h('div.view-head', h('div.titles', h('h1', title), subEl), ...actions);
  return { el, sub: subEl };
}

export function statusTag(j) {
  const t = j.status === 'done' ? 'ok' : j.status === 'failed' ? 'danger' : j.status === 'running' ? 'ember' : '';
  return h('span.tag' + (t ? '.' + t : ''), j.status === 'running' && j.progress != null ? `${Math.round(j.progress * 100)}%` : human(j.status || 'queued'));
}

const UNITS = [[/_m_s$/, ' m/s'], [/_mm_s$/, ' mm/s'], [/_mm$/, ' mm'], [/_deg$/, '°'], [/_s$/, ' s'], [/_n$/, ' N'], [/_pct$/, '%'], [/_g$/, ' g']];
export function metricText(k, v) {
  if (Array.isArray(v)) return `[${v.join(', ')}]`;
  if (typeof v === 'number') {
    const u = UNITS.find(([re]) => re.test(k));
    const n = Math.abs(v) >= 100 || Number.isInteger(v) ? String(v) : String(+v.toPrecision(3));
    return n + (u ? u[1] : '');
  }
  return String(v);
}
export const metricLabel = (k) => human(String(k).replace(/_(m_s|mm_s|mm|deg|s|n|pct|g)$/, ''));

/** One-line summary of a training result (or of live metrics while running). */
export function jobSummary(j) {
  const r = j.result, m = j.metrics || {};
  if (!r) return Object.entries(m).map(([k, v]) => `${metricLabel(k).toLowerCase()} ${metricText(k, v)}`).join(' · ');
  if (r.falls != null && r.episodes) return `falls ${r.falls}/${r.episodes} · settle ${r.settle_s} s`;
  if (r.gains) return Object.entries(r.gains).slice(0, 2).map(([k, v]) => `${k} ${Number(v).toFixed(3)}`).join(' · ') + (r.score != null ? ` · score ${r.score}` : '');
  return Object.entries(r).filter(([, v]) => typeof v === 'number' || typeof v === 'string').slice(0, 3)
    .map(([k, v]) => `${metricLabel(k).toLowerCase()} ${metricText(k, v)}`).join(' · ');
}

export function stat(k, v) { return h('div.stat', h('span.faint', k), h('span.num.stat-v', v)); }

/** Segmented switch for panels that share one slot (narrow screens). `panels` is [[key, label, el], ...].
 *  Inactive panels get .is-off; a page's CSS may show them all again when there is room. */
export function panelSwitch(panels, label) {
  const seg = h('div.seg.panel-seg', { role: 'tablist', 'aria-label': label },
    panels.map(([k, l]) => h('button', { type: 'button', role: 'tab', 'data-k': k, onclick: () => set(k) }, l)));
  function set(k) {
    for (const [pk, , el] of panels) el.classList.toggle('is-off', pk !== k);
    seg.querySelectorAll('button').forEach(b => { const on = b.dataset.k === k; b.setAttribute('aria-pressed', String(on)); b.setAttribute('aria-selected', String(on)); });
  }
  panels.forEach(([, , el]) => el.classList.add('tab-panel'));
  set(panels[0][0]);
  return { el: seg, set };
}
