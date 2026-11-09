// Overview: where a workspace starts. The live CAD design (hero), status and quick actions, bring-up progress, the latest
// training results and missions, firmware at a glance.
import { h, replace, setText, timeAgo } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { send } from '../ws.js';
import { STATE_UI } from '../data/flamy.js';
import { kindLabel } from '../workspace.js';
import { human, navigate, jobSummary, statusTag } from './common.js';
import { cadView } from '../components/cad_view.js';

const ARMED = ['balancing', 'armed_wait', 'wheels_test', 'active', 'calibrating'];

export function overviewView(ws) {
  const id = ws.id;
  const d = () => ws.desc();

  // ---------- hero ----------
  const cad = cadView(ws);   // the robot's URDF + STL meshes, posed from telemetry
  const title = h('h1');
  const kind = h('p.ov-kind');
  const stateChip = h('span.chip', h('span.dot'), h('span.lbl', 'No telemetry'));
  const linkText = h('span.ov-link');
  const facts = h('dl.ov-facts');
  const simBtn = h('button.btn', { onclick: () => send({ type: 'connect', target: 'sim' }) }, icon('simulate'), 'Connect sim');
  const realBtn = h('button.btn', { onclick: () => send({ type: 'connect', target: 'real' }) }, icon('link'), 'Connect robot');
  const armBtn = h('button.btn', { onclick: () => send({ type: 'arm', on: !ARMED.includes(store.get('robot')?.state_name) }) }, icon('arm'), h('span', 'Arm'));
  const liveBtn = h('button.btn.btn-primary', { onclick: () => navigate(id, 'live') }, icon('live'), 'Open Live');
  const hero = h('section.ov-hero',
    h('div.ov-stage', cad.el),
    h('div.ov-hero-info',
      title, kind,
      h('div.ov-status', stateChip, linkText),
      h('div.ov-actions', liveBtn, simBtn, realBtn, armBtn),
      facts));

  // ---------- setup ----------
  const setupBody = h('div.card-body');
  const setupCard = h('section.card.ov-setup', h('div.card-head', h('h2', 'Bring-up'), h('a.btn.btn-sm.btn-quiet', { href: `#/${id}/setup` }, 'Open Setup', icon('chevron'))), setupBody);

  // ---------- training ----------
  const trainBody = h('div.card-body');
  const trainCard = h('section.card.ov-train', h('div.card-head', h('h2', 'Latest training'), h('a.btn.btn-sm.btn-quiet', { href: `#/${id}/train` }, 'Simulate & Train', icon('chevron'))), trainBody);

  // ---------- missions ----------
  const missionBody = h('div.card-body');
  const missionCard = h('section.card.ov-missions', h('div.card-head', h('h2', 'Recent missions'), h('a.btn.btn-sm.btn-quiet', { href: `#/${id}/missions` }, 'Missions', icon('chevron'))), missionBody);

  // ---------- firmware ----------
  const fwBody = h('div.card-body');
  const fwCard = h('section.card.ov-fw', h('div.card-head', h('h2', 'Firmware'), h('a.btn.btn-sm.btn-quiet', { href: `#/${id}/firmware` }, 'Firmware', icon('chevron'))), fwBody);

  function renderDesc() {
    const D = d(); if (!D) return;
    setText(title, D.name);
    setText(kind, `${kindLabel(D.kind)} · v${D.version || '0.1.0'}`);
    const P = D.physical || {}, mp = D.mass_properties || {};
    const size = P.overall_length ? `${P.overall_length} × ${P.overall_width} × ${P.overall_height} mm`
      : P.stretched_diameter ? `⌀ ${P.stretched_diameter} mm stretched`
      : P.height_to_phone_top ? `${P.height_to_phone_top} mm tall` : null;
    replace(facts, [
      mp.total_mass_kg ? ['Mass', `${Number(mp.total_mass_kg).toFixed(2)} kg`] : null,
      size ? ['Size', size] : null,
      D.drive?.max_speed_m_s ? ['Top speed', `${D.drive.max_speed_m_s} m/s`] : null,
      ['Drive', human(D.drive?.interface || '—')],
    ].filter(Boolean).map(([k, v]) => h('div', h('dt', k), h('dd.num', v))));

    // setup
    const steps = D.setup?.steps || [];
    const done = steps.filter(s => s.done).length;
    const next = steps.find(s => !s.done);
    replace(setupBody, steps.length ? [
      h('div.ov-progress', h('span.ov-big.num', `${done}`), h('span.faint', `of ${steps.length} steps done`)),
      h('div.progress' + (done === steps.length ? '.ok' : ''), h('i', { style: { '--v': steps.length ? done / steps.length : 0 } })),
      next ? h('div.ov-next', h('span.faint', 'Next'), h('span.ov-next-title', next.title),
        h('button.btn.btn-sm', { onclick: () => { store.set(`setupFocus:${id}`, next.id); navigate(id, 'setup'); } }, 'Continue'))
        : h('div.ov-next', icon('check'), h('span', `${D.name} is fully brought up.`)),
    ] : h('p.faint', 'No bring-up checklist in this robot\'s manifest.'));

    // firmware
    const F = D.firmware || {};
    replace(fwBody,
      h('div.ov-fw-row', h('span.tag' + (F.status === 'ready' ? '.ok' : ''), F.status === 'ready' ? 'Ready' : 'Planned'),
        h('span.mono', `robots/${id}/firmware`)),
      h('p.faint.ov-fw-note', F.status === 'ready'
        ? `Builds for ${F.envs?.length || 0} board${F.envs?.length === 1 ? '' : 's'}; default ${F.default_env || '—'}.`
        : `No ${D.name} firmware yet. The pin plan for ${F.default_env || 'the board'} is in the manifest.`));
  }
  ws.on('descRev', renderDesc, { now: true });

  ws.on('train', (jobs) => {
    const list = Object.values(jobs).filter(j => j.robot === id).sort((a, b) => (b.t || 0) - (a.t || 0)).slice(0, 4);
    const titles = Object.fromEntries((d()?.training?.jobs || []).map(j => [j.kind, j.title]));
    replace(trainBody, list.length
      ? h('ul.ov-list', list.map(j => h('li', h('div.ov-li-main', h('span.ov-li-title', titles[j.kind] || human(j.kind)), h('span.faint.mono.ov-li-sub', jobSummary(j))), h('div.ov-li-side', statusTag(j), h('span.faint', j.t ? timeAgo(j.t) : '')))))
      : h('p.faint', 'No runs yet. Simulate & Train has this robot\'s jobs.'));
  }, { now: true });

  ws.on('missions', (all) => {
    const list = all.filter(m => (m.robot || id) === id).slice(0, 4);
    replace(missionBody, list.length
      ? h('ul.ov-list', list.map(m => h('li', h('div.ov-li-main', h('span.ov-li-title', m.title), h('span.faint.ov-li-sub', m.report?.text || (m.status === 'running' ? 'In progress' : ''))),
        h('div.ov-li-side', statusTag(m), h('span.faint', m.t ? timeAgo(m.t) : '')))))
      : h('p.faint', 'No missions yet.'));
  }, { now: true });

  ws.on('robot', (s) => {
    const ui = STATE_UI[s.state_name] || { label: s.state_name || '—', tone: '' };
    stateChip.className = 'chip' + (ui.tone ? ' tone-' + ui.tone : '');
    setText(stateChip.querySelector('.lbl'), ui.label);
    const armed = ARMED.includes(s.state_name);
    setText(armBtn.querySelector('span'), armed ? 'Disarm' : 'Arm');
  }, { now: true });
  ws.on('link', (l) => {
    setText(linkText, l.connected ? `${l.target === 'sim' ? 'Simulator' : 'Robot'} · ${l.transport === 'via_phone' ? 'via phone' : l.addr || 'UDP'}${l.rtt_ms != null ? ` · ${Number(l.rtt_ms).toFixed(1)} ms` : ''}` : 'Not connected');
    simBtn.hidden = l.connected && l.target === 'sim';
    realBtn.hidden = l.connected && l.target === 'real';
  }, { now: true });

  // one screen: the CAD hero and its facts on top, the four status cards in a row underneath
  [setupBody, trainBody, missionBody, fwBody].forEach(b => b.classList.add('scroll-y'));
  const el = h('div.view-inner.overview',
    hero,
    h('div.ov-grid', setupCard, trainCard, missionCard, fwCard));
  return { el, destroy: () => cad.destroy() };
}
