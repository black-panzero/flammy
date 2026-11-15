// Shared by the camera_clips*.test.mjs files: one node test per clip of clips.mjs. The clips are split over three
// files only so that `node --test` plays them side by side.
// Kinds 'samecolour', 'floorchange' and 'exposure' are known weaknesses: measured, with a loose bound so a change
// that makes them much worse is noticed.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { SCENARIOS } from './clips.mjs';
import { runClip, evaluate } from './clip_checks.mjs';

export function clipTests(pick) {
  for (const s of SCENARIOS.filter(pick)) {
    // a browser never looks at exactly the moments node does: the clips that hinge on single frames run shifted too
    const phases = ['dark', 'exposure'].includes(s.kind) ? [0, 1 / 30] : [0];
    test(`clip ${s.id}: ${s.title}`, (t) => {
      for (const phase of phases) {
        const { rows } = runClip(s, { phase }), e = evaluate(s, rows);
        for (const c of e.checks) {
          if (c.ok === null) t.diagnostic(`${s.id}${phase ? ` (shifted ${Math.round(phase * 1000)} ms)` : ''}: ${c.detail}`);
          else assert.ok(c.ok, `${c.name}: ${c.detail}${phase ? ` (shifted ${Math.round(phase * 1000)} ms)` : ''}`);
        }
        if (s.kind === 'exposure') assert.ok(e.metrics.falseStopPct <= 35 && e.metrics.forwardAtEnd, `an exposure step stopped it for ${e.metrics.falseStopPct} % of the steps (it was 86 to 100 % before the floor model followed the exposure)`);
        if (s.kind === 'floorchange') assert.ok(e.metrics.blockedAtEdgeM == null || e.metrics.blockedAtEdgeM < 0.8, `the floor change must not close the way from far off (${e.metrics.blockedAtEdgeM} m)`);
      }
    });
  }
}
