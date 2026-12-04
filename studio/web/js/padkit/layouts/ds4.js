// DualShock 4 (PS4) front view, W3C "standard" gamepad mapping (Chrome, Edge, Safari; Firefox on Linux
// reports a non-standard mapping and the picture can disagree with the hardware there).
// Coordinates are in viewBox units (see VB). Each control has:
//   anchor  where its leader line starts (on the drawing)
//   callout where its label sits; side says which way the label grows (left | right | top | bottom)

const VB = [130, 10, 1140, 735];   // x, y, width, height: the labels hang outside the drawing
const LX = 330, RX = 1070;        // label columns
const ROWS = [95, 155, 225, 285, 345, 405, 480, 545, 610];

const c = (id, index, type, label, glyph, anchor, callout, side) => ({ id, index, type, label, glyph, anchor, callout, side });

const controls = [
  c('l2', 6, 'trigger', 'L2', 'L2', [470, 162], [LX, ROWS[0]], 'left'),
  c('l1', 4, 'button', 'L1', 'L1', [450, 188], [LX, ROWS[1]], 'left'),
  c('up', 12, 'button', 'D-pad up', '↑', [455, 300], [LX, ROWS[2]], 'left'),
  c('left', 14, 'button', 'D-pad left', '←', [418, 330], [LX, ROWS[3]], 'left'),
  c('right', 15, 'button', 'D-pad right', '→', [492, 330], [LX, ROWS[4]], 'left'),
  c('down', 13, 'button', 'D-pad down', '↓', [455, 360], [LX, ROWS[5]], 'left'),
  c('l3', 10, 'button', 'L3 (press left stick)', 'L3', [590, 445], [LX, ROWS[6]], 'left'),
  c('lx', 0, 'axis', 'Left stick ← →', 'LS ↔', [548, 445], [LX, ROWS[7]], 'left'),
  c('ly', 1, 'axis', 'Left stick ↑ ↓', 'LS ↕', [590, 487], [LX, ROWS[8]], 'left'),

  c('r2', 7, 'trigger', 'R2', 'R2', [930, 162], [RX, ROWS[0]], 'right'),
  c('r1', 5, 'button', 'R1', 'R1', [950, 188], [RX, ROWS[1]], 'right'),
  c('triangle', 3, 'button', 'Triangle', '△', [945, 292], [RX, ROWS[2]], 'right'),
  c('circle', 1, 'button', 'Circle', '○', [983, 330], [RX, ROWS[3]], 'right'),
  c('square', 2, 'button', 'Square', '□', [907, 330], [RX, ROWS[4]], 'right'),
  c('cross', 0, 'button', 'Cross', '✕', [945, 368], [RX, ROWS[5]], 'right'),
  c('r3', 11, 'button', 'R3 (press right stick)', 'R3', [810, 445], [RX, ROWS[6]], 'right'),
  c('rx', 2, 'axis', 'Right stick ← →', 'RS ↔', [852, 445], [RX, ROWS[7]], 'right'),
  c('ry', 3, 'axis', 'Right stick ↑ ↓', 'RS ↕', [810, 487], [RX, ROWS[8]], 'right'),

  c('share', 8, 'button', 'Share', 'Share', [548, 232], [480, 38], 'top'),
  c('touchpad', 17, 'button', 'Touchpad click', 'Pad', [700, 250], [700, 38], 'top'),
  c('options', 9, 'button', 'Options', 'Options', [852, 232], [920, 38], 'top'),
  c('ps', 16, 'button', 'PS button', 'PS', [700, 430], [700, 712], 'bottom'),
];

// The drawing. Elements with data-ctl light up with their control; .pk-cap[data-cap] are the stick caps.
function svg() {
  const key = (id, el) => el.replace(/^<(\w+)/, `<$1 class="pk-key" data-ctl="${id}"`);
  const dpadArm = (id, x, y, w, hh, arrow) => `<g>${key(id, `<rect x="${x}" y="${y}" width="${w}" height="${hh}" rx="7"/>`)}<path class="pk-glyph" d="${arrow}"/></g>`;
  const face = (id, cx, cy, glyph) => `<g>${key(id, `<circle cx="${cx}" cy="${cy}" r="19"/>`)}${glyph}</g>`;
  return `
  <g class="pk-shoulders">
    ${key('l2', '<rect x="440" y="146" width="112" height="48" rx="14"/>')}
    ${key('r2', '<rect x="848" y="146" width="112" height="48" rx="14"/>')}
    ${key('l1', '<rect x="428" y="176" width="134" height="40" rx="13"/>')}
    ${key('r1', '<rect x="838" y="176" width="134" height="40" rx="13"/>')}
  </g>
  <path class="pk-body" d="M 520 196 L 880 196 C 940 196 980 210 1000 250 C 1025 300 1040 380 1050 450 C 1062 540 1060 600 1020 625 C 980 650 935 630 915 590 C 895 545 870 505 830 495 L 570 495 C 530 505 505 545 485 590 C 465 630 420 650 380 625 C 340 600 338 540 350 450 C 360 380 375 300 400 250 C 420 210 460 196 520 196 Z"/>
  <path class="pk-crease" d="M 392 560 C 410 520 440 500 470 497 M 1008 560 C 990 520 960 500 930 497"/>
  <circle class="pk-well" cx="455" cy="330" r="66"/>
  <circle class="pk-well" cx="945" cy="330" r="66"/>
  ${key('touchpad', '<rect x="590" y="208" width="220" height="132" rx="16"/>')}
  ${key('share', '<rect x="541" y="216" width="14" height="32" rx="7"/>')}
  ${key('options', '<rect x="845" y="216" width="14" height="32" rx="7"/>')}
  ${dpadArm('up', 441, 282, 28, 38, 'M455 292 l-6 9 h12 z')}
  ${dpadArm('down', 441, 340, 28, 38, 'M455 368 l-6 -9 h12 z')}
  ${dpadArm('left', 403, 316, 38, 28, 'M413 330 l9 -6 v12 z')}
  ${dpadArm('right', 469, 316, 38, 28, 'M497 330 l-9 -6 v12 z')}
  ${face('triangle', 945, 292, '<path class="pk-glyph pk-glyph-line" d="M945 282 l9 15 h-18 z"/>')}
  ${face('circle', 983, 330, '<circle class="pk-glyph pk-glyph-line" cx="983" cy="330" r="8"/>')}
  ${face('square', 907, 330, '<rect class="pk-glyph pk-glyph-line" x="900" y="323" width="14" height="14" rx="1.5"/>')}
  ${face('cross', 945, 368, '<path class="pk-glyph pk-glyph-line" d="M938 361 l14 14 M952 361 l-14 14"/>')}
  <g class="pk-grille">${[0, 1, 2].map(r => [0, 1, 2, 3].map(i => `<circle cx="${679 + i * 14 + (r % 2) * 7}" cy="${365 + r * 11}" r="3"/>`).join('')).join('')}</g>
  ${key('ps', '<circle cx="700" cy="430" r="15"/>')}
  <g>
    <circle class="pk-stick-well" cx="590" cy="445" r="46"/>
    <g class="pk-cap" data-cap="l">${key('l3', '<circle cx="590" cy="445" r="31"/>')}<circle class="pk-cap-ring" cx="590" cy="445" r="20"/></g>
  </g>
  <g>
    <circle class="pk-stick-well" cx="810" cy="445" r="46"/>
    <g class="pk-cap" data-cap="r">${key('r3', '<circle cx="810" cy="445" r="31"/>')}<circle class="pk-cap-ring" cx="810" cy="445" r="20"/></g>
  </g>`;
}

export const DS4 = {
  id: 'ds4',
  name: 'DualShock 4',
  family: 'PlayStation 4 controller',
  viewBox: VB,
  controls,
  svg,
  // stick caps: which axes move them (the view moves each cap by up to `travel` viewBox units)
  sticks: [{ cap: 'l', x: 'lx', y: 'ly' }, { cap: 'r', x: 'rx', y: 'ry' }],
  travel: 14,
  // leader-line knee: the x where a side label's line turns towards the control
  knee: { left: 380, right: 1020 },
};
