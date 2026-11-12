// Hardware: what the robot is made of. Render gallery, bill of materials, physical and mass
// properties, joints, docs. Everything comes from the workspace descriptor (robots/<id>/robot.yaml).
import { h, replace, setText } from '../ui.js';
import { icon } from '../icons.js';
import { kindLabel } from '../workspace.js';
import { human, pageHead } from './common.js';

const PART = { drive_motors: 'Drive motors', servos: 'Servos', bus: 'Servo bus adapter', motors: 'Motors', drivers: 'Motor drivers', alt_motors: 'DC gearmotors', imu: 'IMU', mcu: 'Microcontroller', battery: 'Battery', regulator: 'Regulator', phone: 'Phone', wheels: 'Wheels' };
const MM = (v) => `${v} mm`;
const size = (b) => b >= 1e6 ? `${(b / 1e6).toFixed(1)} MB` : `${Math.max(1, Math.round(b / 1e3))} kB`;
const fileLink = (f) => h('a.cad-file', { href: f.url, download: f.name, title: `${f.name} · ${size(f.bytes)}` }, f.format);

function physRows(P) {
  return Object.entries(P || {}).filter(([, v]) => typeof v === 'number').map(([k, v]) => [human(k), /_deg$/.test(k) ? `${v}°` : MM(v)]);
}
function massRows(mp) {
  const rows = [];
  if (mp.total_mass_kg != null) rows.push(['Total mass', `${Number(mp.total_mass_kg).toFixed(3)} kg`]);
  const com = mp.com_from_axle_m || mp.com_m;
  if (Array.isArray(com)) rows.push([mp.com_from_axle_m ? 'CoM from axle' : 'Centre of mass', com.map(x => (x * 1000).toFixed(1)).join(', ') + ' mm']);
  if (mp.com_height_above_ground_m != null) rows.push(['CoM height', `${(mp.com_height_above_ground_m * 1000).toFixed(1)} mm`]);
  if (mp.pitch_inertia_about_axle_kg_m2 != null) rows.push(['Pitch inertia', `${mp.pitch_inertia_about_axle_kg_m2.toExponential(3)} kg·m²`]);
  if (mp.equivalent_pendulum_length_m != null) rows.push(['Pendulum length', `${(mp.equivalent_pendulum_length_m * 1000).toFixed(1)} mm`]);
  if (mp.servo?.stall_nm != null) rows.push(['Servo stall', `${mp.servo.stall_nm} N·m`]);
  if (mp.leg_links_kg?.per_leg != null) rows.push(['Mass per leg', `${(mp.leg_links_kg.per_leg * 1000).toFixed(0)} g`]);
  return rows;
}

export function hardwareView(ws) {
  const id = ws.id;
  const head = pageHead('Hardware', '');
  const gallery = h('section.hw-gallery');
  const specs = h('div.hw-specs.scroll-y'), lower = h('div.hw-lower');
  let shown = 0;
  const renderName = (u) => human(decodeURIComponent(u.split('/').pop()).replace(/\.\w+$/, '').replace(new RegExp('^' + id + '_'), '').replace('front34', 'front three-quarter').replace('rear34', 'rear three-quarter'));

  function render() {
    const D = ws.desc(); if (!D) return;
    setText(head.sub, `${kindLabel(D.kind)} · v${D.version || '0.1.0'} · source of truth: robots/${id}/robot.yaml`);
    const renders = D.hardware?.renders || [];
    // ---- gallery
    if (renders.length) {
      shown = Math.min(shown, renders.length - 1);
      const main = h('div.hw-main', h('img', { src: renders[shown], alt: `${D.name}, ${renderName(renders[shown])}`, decoding: 'async' }));
      const thumbs = h('div.hw-thumbs', { role: 'tablist', 'aria-label': 'Renders' }, renders.map((u, i) =>
        h('button.hw-thumb', { role: 'tab', 'aria-selected': String(i === shown), 'aria-label': renderName(u), onclick: () => { shown = i; render(); } }, h('img', { src: u, alt: '', loading: 'lazy', decoding: 'async' }))));
      replace(gallery, main, h('div.hw-gallery-side', h('p.hw-caption', renderName(renders[shown])), thumbs));
    } else replace(gallery, h('div.empty', icon('camera'), h('strong', 'No renders yet'), h('p', `Renders in robots/${id}/cad/renders/ appear here.`)));

    // ---- BOM
    const comps = Object.entries(D.hardware?.bom || D.components || {});
    let total = 0;
    const bomRows = comps.map(([key, c]) => {
      const alt = key === 'alt_motors', qty = c.count || (key === 'wheels' ? 2 : 1), line = c.mass != null ? c.mass * qty : null;
      if (!alt && line != null) total += line;
      return h('tr' + (alt ? '.is-alt' : ''),
        h('td', h('div.bom-name', PART[key] || human(key), alt ? h('span.tag', 'alternative') : null), h('div.faint.bom-type', c.type), c.note ? h('div.faint.bom-type', c.note) : null),
        h('td.r.mono', String(qty)), h('td.r.mono', c.mass != null ? String(c.mass) : '—'), h('td.r.mono', line == null ? '—' : String(line)));
    });
    const bom = h('section.card.bom',
      h('div.card-head', h('h2', 'Bill of materials'), h('span.sub', 'grams; blanks are not weighed yet')),
      h('div.card-body', h('table.table',
        h('thead', h('tr', h('th', 'Part'), h('th.r', 'Qty'), h('th.r', 'Each'), h('th.r', 'Total'))), h('tbody', bomRows),
        h('tfoot', h('tr', h('td', h('strong', 'Known mass')), h('td'), h('td'), h('td.r.mono', h('strong', `${total} g`)))))));

    // ---- physical + mass
    const phys = physRows(D.physical);
    const drive = [['Top speed', `${D.drive?.max_speed_m_s ?? '—'} m/s`], ['Max turn', `${D.drive?.max_turn_rad_s ?? '—'} rad/s`], ['Drive', human(D.drive?.interface || '—')]];
    const dims = h('section.card.dims',
      h('div.card-head', h('h2', 'Physical'), h('span.sub', 'from CAD')),
      h('div.card-body.dim-grid', [...phys, ...drive].map(([k, v]) => h('div.dim', h('span.faint', k), h('span.num', v)))));
    const mrows = massRows(D.mass_properties || {});
    const mass = mrows.length ? h('section.card.mass',
      h('div.card-head', h('h2', 'Mass properties'), h('span.sub', D.mass_properties?.measured ? 'measured' : 'from CAD; not measured yet')),
      h('div.card-body.dim-grid', mrows.map(([k, v]) => h('div.dim', h('span.faint', k), h('span.num', v))))) : null;

    // ---- joints
    const joints = D.joints || [];
    let jointBody;
    if (joints.length === 18 && D.layout?.leg_angles_deg) {
      const angles = D.layout.leg_angles_deg;
      jointBody = h('table.table', h('thead', h('tr', h('th', 'Leg'), h('th.r', 'Angle'), h('th', 'Coxa'), h('th', 'Femur'), h('th', 'Tibia'))),
        h('tbody', angles.map((a, i) => h('tr', h('td', `Leg ${i}`), h('td.r.mono', `${a}°`), ...[0, 1, 2].map(k => h('td.mono.faint', `#${i * 3 + k}`))))));
    } else jointBody = h('ol.joint-list', joints.map((j, i) => h('li', h('span.mono.faint', String(i)), h('span.mono', j))));
    const jointsCard = h('section.card.joints-card',
      h('div.card-head', h('h2', 'Joints'), h('span.sub', joints.length ? `${joints.length} · JOINTS order, radians` : '')),
      h('div.card-body', joints.length ? jointBody : h('p.faint', D.capabilities?.includes('balance') ? 'Two wheels, no articulated joints. Pitch comes from the IMU.' : 'No articulated joints.')));

    // ---- CAD files: the whole robot, the disassembled view, one row per part, and everything as one zip
    const C = D.hardware?.cad || {};
    const asm = C.assembly || [], cparts = C.parts || [], expl = C.exploded || [];
    const cadCard = h('section.card.cad-card',
      h('div.card-head', h('h2', 'CAD files'),
        C.zip_url ? h('a.btn.btn-sm.cad-zip', { href: C.zip_url, download: C.zip_name, title: `${C.zip_files} STEP and STL files, ${size(C.zip_bytes)} before zipping` }, icon('download'), 'Download all (.zip)') : null),
      h('div.card-body', (asm.length || cparts.length) ? [
        h('h3.cad-group', 'Whole robot'),
        asm.length ? h('ul.cad-list', asm.map(f => h('li', h('span.cad-name.mono', f.name), h('span.faint.num', size(f.bytes)), fileLink(f))))
          : h('p.faint', 'No assembly file yet.'),
        expl.length ? h('h3.cad-group', 'Disassembled') : null,
        expl.length ? h('ul.cad-list', expl.map(u => h('li',
          h('button.cad-explode', { type: 'button', onclick: () => { const i = renders.indexOf(u); if (i >= 0) { shown = i; render(); } } }, icon('layers'), 'Show the exploded view'),
          h('a.cad-file', { href: u, download: decodeURIComponent(u.split('/').pop()) }, 'PNG')))) : null,
        h('h3.cad-group', `Individual files · ${cparts.length} ${C.parts_kind || 'parts'}`),
        cparts.length ? h('ul.cad-list', cparts.map(p => h('li', h('span.cad-name.mono', p.name), h('span.cad-links', p.files.map(fileLink)))))
          : h('p.faint', 'No part files yet.'),
      ] : h('p.faint', `No CAD files yet. STEP files in robots/${id}/cad/ and parts in cad/parts/ appear here.`)));

    // ---- docs
    const docs = D.hardware?.docs || [];
    const docsCard = h('section.card.docs',
      h('div.card-head', h('h2', 'Docs')),
      h('div.card-body', docs.length ? h('ul.doc-list', docs.map(d => h('li', icon('doc'),
        h('a.doc-title', { href: `#/${id}/setup` }, d.title), h('span.mono.faint.doc-path', d.url.replace(/^\//, ''))))) : h('p.faint', 'No docs listed.')));

    // every lower card scrolls inside itself, so the page never does
    // a robot without articulated joints gives that slot to the docs
    for (const c of [bom, jointsCard, docsCard, cadCard]) c.querySelector('.card-body')?.classList.add('scroll-y');
    replace(specs, dims, mass, joints.length ? docsCard : null);
    replace(lower, bom, cadCard, joints.length ? jointsCard : docsCard);
  }

  ws.on('descRev', render, { now: true });
  const el = h('div.view-inner.builder', head.el, h('div.hw-top', gallery, specs), lower);
  return { el };
}
