// Simulate & Train → "Hardware checks in sim" (W4): the robot's setup skills (the same ones the Setup steps run,
// with the same titles, needs and lift confirmation), run with `context: "sim"` against the sim robot.
// Rehearsals only: Studio never ticks or evaluates Setup steps from them (STUDIO_API.md "Setup").
import { h, replace } from '../ui.js';
import { icon } from '../icons.js';
import { send } from '../ws.js';
import { actionPanel, runFor, skillsOf, simLinked } from './setup_action.js';

const TAG = { done: ['ok', 'Passed'], failed: ['danger', 'Failed'], refused: ['warn', 'Not run'], running: ['ember', 'Running'], pending: ['ember', 'Starting'] };

export function simChecks(ws, { onSetup }) {
  const list = h('ul.sc-list.scroll-y', { role: 'list' });
  const detail = h('div.sc-detail.scroll-y');
  const note = h('p.sc-note',
    h('span', 'Rehearsals on the simulated robot. Each one is the same process its Setup step runs on the real robot, so you can learn the flow and read the output first. They never tick Setup steps.'),
    h('button.btn.btn-sm.btn-quiet', { onclick: onSetup }, 'Open Setup', icon('chevron')));
  const simOff = h('div.sc-simoff', { hidden: true },
    h('span', 'The sim is not running.'),
    h('button.btn.btn-sm.btn-primary', { onclick: () => send({ type: 'sim', action: 'start' }) }, icon('play'), 'Start sim'));
  const el = h('section.card.sc', { 'aria-label': 'Hardware checks in sim' },
    h('div.sc-head', note, simOff),
    h('div.sc-body', list, detail));

  let picked = null, panel = null, key = '';
  function stepsFor(D) {
    // the Setup step each skill belongs to, for its title
    const byAction = new Map((D.setup?.steps || []).filter(s => s.action?.startsWith('skill.')).map(s => [s.action, s]));
    return Object.entries(skillsOf(D)).map(([name, k]) => ({ name, skill: k, step: byAction.get(`skill.${name}`) || null }));
  }
  function render() {
    const D = ws.desc(); if (!D) return;
    simOff.hidden = simLinked();
    const items = stepsFor(D);
    if (!items.length) {
      replace(list); panel?.destroy(); panel = null;
      replace(detail, h('div.empty', icon('setup'), h('strong', 'No hardware checks'), h('p', `${D.name}'s manifest has no setup skills (robot.yaml \`skills:\`).`)));
      key = ''; return;
    }
    if (!picked || !items.some(x => x.name === picked)) picked = items[0].name;
    replace(list, items.map(({ name, skill, step }) => {
      const r = runFor(D.id, null, `skill.${name}`, 'sim');
      const [tone, word] = r ? TAG[r.status] || ['', r.status] : ['', ''];
      return h('li', h('button.sc-item' + (name === picked ? '.is-sel' : ''), { 'aria-pressed': String(name === picked), onclick: () => { picked = name; render(); } },
        h('span.sc-item-top', h('strong', skill.title || name), word ? h('span.tag' + (tone ? '.' + tone : ''), word) : null),
        h('span.sc-item-sub', step ? `Setup: ${step.title}` : 'Maintenance check'),
        (skill.needs || []).length ? h('span.sc-needs', skill.needs.map(n => h('span.sc-need', n))) : null));
    }));
    const k = JSON.stringify([D.id, picked, skillsOf(D)[picked]]);
    if (k === key) return;
    key = k;
    panel?.destroy();
    panel = actionPanel({ id: `sim:${picked}`, action: `skill.${picked}`, skill: { name: picked, ...skillsOf(D)[picked] } }, D, {
      context: 'sim', onStartSim: () => send({ type: 'sim', action: 'start' }),
    });
    replace(detail, panel.el);
  }
  ws.on('descRev', render, { now: true });
  ws.on('setupRuns', render);
  ws.on('link', render);
  ws.on('sim', render);
  render();
  return { el, render };
}
