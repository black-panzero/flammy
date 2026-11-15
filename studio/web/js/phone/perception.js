// Perception for the phone app: what one small camera picture says about the way ahead.
// Plain JavaScript on a 160x120 frame, about 1 ms per frame on a laptop; no libraries, no model.
//
//   const p = createPerception({ width: 160, height: 120 });
//   const r = p.process(rgba, w, h, { t: performance.now() });
//   r.free = [left, centre, right]   0..1, how far up the picture the floor continues (1 = to the horizon)
//   r.blocked, r.close               the way ahead is closed (with hysteresis) / closed right in front
//   r.bias                           left half minus right half of the floor: + = more room on the left
//   r.dark, r.stale                  cannot see
//   r.motion, r.looming, r.approaching
//   r.target = { x: -1..1, y: -1..1, size: 0..1, seen }   after setTarget(x, y)
//
// What this is, honestly:
//   * One camera gives no depth. "Free" is "these pixels look like the floor just in front of me". The floor is
//     learnt from a strip at the bottom centre of the picture, so the robot must start with clear floor ahead.
//   * Thin lines on the floor (gaps between boards, tile grout) are not obstacles: see columns(). The price: a
//     thing thinner than about 3 cm that does not reach above the horizon in the picture (a cable, a low sill) is
//     not seen, and a thin leg the colour of the wall behind it can be missed.
//   * A change of the camera's exposure is followed when the whole picture changes by one factor: see
//     globalGain(). A floor that blows out to white still closes the way for a second or two.
//   * It is fooled by: a floor that changes colour or material (rug edge, tile to wood: read as an obstacle, the
//     safe side, and the robot will not cross it), an obstacle the same colour as the floor (NOT seen: the unsafe
//     side), hard shadows and sun patches (read as obstacles), glass and mirrors (floor seen through or in them
//     counts as free), shiny floors with reflections, very dark rooms, and anything above the floor line that
//     does not touch the floor in view (table tops, chair seats, overhangs).
//   * Looming is a coarse two-patch estimate. It says "the middle of the picture is growing", which also happens
//     when the robot itself drives at a wall. It is a reason to slow down, never proof that the way is free.
//   * The colour target is a colour, not an object: anything else of that colour is the target too.
// Measured on scripted clips (tests/js/clips.mjs, tests/camera_e2e.py); the numbers are in docs/PHONE_APP_PLAN.md.
// The pure part below uses typed arrays only, so node can test it. The browser part is at the end of the file.

export const PERCEPTION_DEFAULTS = {
  width: 160, height: 120,
  cell: 4,              // px per grid cell
  horizon: 0.5,         // where the floor meets the horizon, as a fraction of the height from the top (level camera)
  corridor: 1.07,       // (robot half width + margin) / camera height: 0.16 m / 0.15 m. Wider = more careful
  stripRows: 4,         // floor sample: bottom 4 cell rows (16 px) ...
  stripFrom: 0.3, stripTo: 0.7,   // ... over the middle 40 % of the width
  learnFrames: 3,       // frames of an even strip before the floor is known
  adapt: 0.04,          // floor model follows the strip this fast per frame (about 2.5 s at 10 Hz)
  tolY: 26, tolC: 10, tolT: 8, k: 3,   // a cell is floor within max(k * spread, tol) of the model
  blockOn: 0.30, blockOff: 0.40, close: 0.14,
  darkMean: 30, dimMean: 45, dimStd: 5,
  thin: 0.2,            // lines on the floor narrower than this x the camera height (3 cm) are not obstacles
  targetTol: 0.055,
};

const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);

function median(buf, n) {       // buf is scratch: sorted in place
  const a = buf.subarray(0, n); a.sort();
  return n ? (n & 1 ? a[n >> 1] : 0.5 * (a[(n >> 1) - 1] + a[n >> 1])) : 0;
}

export function createPerception(options = {}) {
  const cfg = { ...PERCEPTION_DEFAULTS, ...options };
  const W = cfg.width, H = cfg.height, CS = cfg.cell;
  const GW = Math.floor(W / CS), GH = Math.floor(H / CS), N = GW * GH;
  const cY = new Float32Array(N), cA = new Float32Array(N), cB = new Float32Array(N), cT = new Float32Array(N);
  const prevY = new Float32Array(N), isFloor = new Uint8Array(N);
  const colRaw = new Float32Array(GW), cols = new Float32Array(GW);
  const profA = new Float32Array(W), profB = new Float32Array(W);
  let prof = profA, profPrev = profB, haveProf = false, havePrev = false;
  const BX = 8, BY = 6, blkPrev = new Float32Array(BX * BY), blkR = new Float32Array(BX * BY);
  let haveBlk = false, gains = [], stripOk = false;
  const tCount = new Uint8Array(N), tSeen = new Uint8Array(N), queue = new Int32Array(N);
  const xs = new Int32Array(W), ys = new Int32Array(H);
  let mapW = 0, mapH = 0;
  const scratch = new Float32Array(N);

  // floor model: centre and spread of [luma, colour a, colour b, texture]
  const mu = new Float32Array(4), sd = new Float32Array(4), acc = new Float32Array(8);
  let ready = false, learnN = 0;
  let free = [0, 0, 0], haveFree = false, blocked = true;
  let expand = 0, approachN = 0, bias = 0;       // bias: left half minus right half of the floor, + = more room on the left
  let target = null, pendingTap = null, lastTarget = null, lostFrames = 0;
  let last = blank(0);

  function blank(t) {
    return { t, ready: false, learning: true, dark: false, stale: false, brightness: 0, free: [0, 0, 0], blocked: true, close: true,
      floorChanged: false, columns: cols, gridW: GW, motion: 0, looming: 0, approaching: false, target: target ? { x: 0, y: 0, size: 0, seen: false } : null };
  }

  function mapSize(w, h) {
    if (w === mapW && h === mapH) return;
    for (let x = 0; x < W; x++) xs[x] = Math.min(w - 1, Math.floor((x + 0.5) * w / W));
    for (let y = 0; y < H; y++) ys[y] = Math.min(h - 1, Math.floor((y + 0.5) * h / H));
    mapW = w; mapH = h;
  }

  // 1. cell statistics: mean luma, two brightness-normalised colour axes, texture (mean luma step inside the cell)
  function cells(d, w) {
    let sumY = 0, sumY2 = 0;
    const n = CS * CS;
    for (let gy = 0; gy < GH; gy++) {
      for (let gx = 0; gx < GW; gx++) {
        let r = 0, g = 0, b = 0, tex = 0, py = 0;
        for (let sy = 0; sy < CS; sy++) {
          const row = ys[gy * CS + sy] * w;
          let px = 0;
          for (let sx = 0; sx < CS; sx++) {
            const i = (row + xs[gx * CS + sx]) * 4;
            const R = d[i], G = d[i + 1], B = d[i + 2];
            r += R; g += G; b += B;
            const y = (R * 77 + G * 150 + B * 29) >> 8;
            if (sx) tex += y > px ? y - px : px - y;
            px = y;
            if (sx === 0) { if (sy) tex += y > py ? y - py : py - y; py = y; }
          }
        }
        r /= n; g /= n; b /= n;
        const y = 0.30 * r + 0.59 * g + 0.11 * b, k = 128 / (y + 32), c = gy * GW + gx;
        cY[c] = y; cA[c] = (r - g) * k; cB[c] = (0.5 * (r + g) - b) * k; cT[c] = tex / (CS * (CS - 1) + CS - 1);
        sumY += y; sumY2 += y * y;
      }
    }
    const mean = sumY / N;
    return { mean, std: Math.sqrt(Math.max(0, sumY2 / N - mean * mean)) };
  }

  // 1b. did the whole picture get brighter or darker at once? That is the camera changing its exposure (or a lamp
  // switched), not the floor changing. Compare 48 big blocks with the frame before: when nearly all of them moved by
  // the same factor, return it. Things that move in the picture change a few blocks by different factors, so they give 1.
  function globalGain() {
    const bw = Math.floor(GW / BX), bh = Math.floor(GH / BY);
    let n = 0;
    for (let by = 0; by < BY; by++) for (let bx = 0; bx < BX; bx++) {
      let sum = 0;
      for (let y = by * bh; y < (by + 1) * bh; y++) for (let x = bx * bw; x < (bx + 1) * bw; x++) sum += cY[y * GW + x];
      const v = sum / (bw * bh), b = by * BX + bx, was = blkPrev[b];
      blkPrev[b] = v;
      if (haveBlk && v > 16 && v < 240 && was > 16 && was < 240) blkR[n++] = Math.log(v / was);
    }
    const ok = haveBlk && n >= 0.4 * BX * BY; haveBlk = true;       // blown-out or black blocks do not count
    if (!ok) return 1;
    const a = blkR.subarray(0, n); a.sort();
    // nearly all of them, not just most: a wall or a box that suddenly fills the floor part of the picture changes
    // more than half of the blocks by one factor too, but leaves the rest alone
    const m = a[n >> 1], spread = a[Math.floor(0.9 * (n - 1))] - a[Math.ceil(0.1 * (n - 1))];
    return Math.abs(m) > 0.04 && Math.abs(m) < 0.6 && spread < Math.max(0.08, 0.6 * Math.abs(m)) ? Math.exp(m) : 1;
  }
  function scaleModel(g) {
    const y0 = mu[0], kc = g * (y0 + 32) / (g * y0 + 32);          // the colour axes are almost, not quite, free of brightness
    mu[0] *= g; sd[0] *= g; mu[3] *= g; sd[3] = Math.max(1.5, sd[3] * g); mu[1] *= kc; mu[2] *= kc;
  }

  // 2. the floor strip: robust centre and spread per channel
  function strip() {
    const x0 = Math.floor(GW * cfg.stripFrom), x1 = Math.ceil(GW * cfg.stripTo), y0 = GH - cfg.stripRows;
    const out = acc; let n = 0;
    const ch = [cY, cA, cB, cT];
    for (let k = 0; k < 4; k++) {
      n = 0;
      for (let y = y0; y < GH; y++) for (let x = x0; x < x1; x++) scratch[n++] = ch[k][y * GW + x];
      const m = median(scratch, n);
      n = 0;
      for (let y = y0; y < GH; y++) for (let x = x0; x < x1; x++) scratch[n++] = Math.abs(ch[k][y * GW + x] - m);
      out[k] = m; out[4 + k] = 1.4826 * median(scratch, n);
    }
    return out;
  }
  // A strip that looks just like the picture above the horizon is a wall right in front, not floor: do not learn it.
  function looksLikeWall(s) {
    const top = Math.max(1, Math.round(GH * cfg.horizon) - 2), tY = Math.max(cfg.k * s[4], cfg.tolY), tC = Math.max(cfg.k * s[5], cfg.k * s[6], cfg.tolC);
    let n = 0;
    for (let c = 0; c < top * GW; c++) if (Math.abs(cY[c] - s[0]) <= tY && Math.abs(cA[c] - s[1]) <= tC && Math.abs(cB[c] - s[2]) <= tC) n++;
    return n > 0.5 * top * GW;
  }
  const tol = (k) => Math.max(cfg.k * sd[k], k === 0 ? cfg.tolY : k === 3 ? cfg.tolT : cfg.tolC);
  function matches(y, a, b, t) {
    return Math.abs(y - mu[0]) <= tol(0) && Math.abs(a - mu[1]) <= tol(1) && Math.abs(b - mu[2]) <= tol(2) && t <= mu[3] + tol(3);
  }

  // is there a thin upright thing in columns x0..x1? Looked for just above the horizon: a bar that differs from the
  // picture two cells to its left and two cells to its right
  function standsUp(x0, x1, hz) {
    const differs = (a, b) => Math.abs(cY[a] - cY[b]) > 20 || Math.abs(cA[a] - cA[b]) > 8 || Math.abs(cB[a] - cB[b]) > 8;
    for (let y = Math.max(0, hz - 3); y < hz - 1; y++) {
      const l = x0 - 2, r = x1 + 2;
      for (let x = x0; x <= x1; x++) {
        const c = y * GW + x;
        if ((l < 0 || differs(c, y * GW + l)) && (r >= GW || differs(c, y * GW + r)) && (l >= 0 || r < GW)) return true;
      }
    }
    return false;
  }

  // 3. per column: how far up from the bottom the floor continues (one odd cell is forgiven)
  function columns(hz) {
    const tY = tol(0), tA = tol(1), tB = tol(2), tT = mu[3] + tol(3), maxRun = GH - hz;
    for (let c = 0; c < N; c++) {
      isFloor[c] = Math.abs(cY[c] - mu[0]) <= tY && Math.abs(cA[c] - mu[1]) <= tA && Math.abs(cB[c] - mu[2]) <= tB && cT[c] <= tT ? 1 : 0;
    }
    // Thin lines on the floor (gaps between boards, tile grout, a cable) are not obstacles. A run of one odd cell in
    // a row is forgiven, and of two where two cells are still narrower than `thin` x the camera height on the floor
    // (3 cm: the bottom third of the picture), unless something just as thin stands up through the horizon in the same columns: a line on the floor
    // can never reach above the horizon, a chair leg does.
    for (let y = hz; y < GH; y++) {
      const allow = (y - hz + 1) * cfg.thin >= 2 ? 2 : 1;       // one cell anywhere (a cell is the finest it can tell), two near the wheels
      for (let x = 0; x < GW; x++) {
        if (isFloor[y * GW + x]) continue;
        let x1 = x; while (x1 + 1 < GW && !isFloor[y * GW + x1 + 1]) x1++;
        if (x1 - x < allow && !standsUp(x, x1, hz)) for (let k = x; k <= x1; k++) isFloor[y * GW + k] = 2;
        x = x1;
      }
    }
    for (let x = 0; x < GW; x++) {
      let run = 0;
      for (let y = GH - 1; y >= hz; y--) {
        if (isFloor[y * GW + x]) { run = GH - y; continue; }
        // a speck or a line across the way (a seam, grout): one odd cell with floor again above it, two near the wheels
        if (y > hz && isFloor[(y - 1) * GW + x]) continue;
        if (y > hz + 1 && (y - hz + 1) * cfg.thin >= 2 && !isFloor[(y - 1) * GW + x] && isFloor[(y - 2) * GW + x]) { y--; continue; }
        break;
      }
      colRaw[x] = Math.min(1, run / maxRun);
    }
    for (let x = 0; x < GW; x++) {      // median of 3 neighbours: one wrong column does not decide anything
      const a = colRaw[Math.max(0, x - 1)], b = colRaw[x], c = colRaw[Math.min(GW - 1, x + 1)];
      cols[x] = Math.max(Math.min(a, b), Math.min(Math.max(a, b), c));
    }
    // left and right: average over the outer parts. Centre: the nearest thing whose foot is inside the strip of
    // floor the robot would roll over (a trapezoid in the picture: wide at the bottom, a point at the horizon).
    const nl = Math.floor(GW * 0.35);
    let l = 0, r = 0, c = 1;
    for (let x = 0; x < nl; x++) { l += cols[x]; r += cols[GW - 1 - x]; }
    for (let x = 0; x < GW; x++) {
      if (cols[x] >= 1) continue;
      const rows = (1 - cols[x]) * maxRun, dx = Math.abs(x + 0.5 - GW / 2);
      if (rows * cfg.corridor >= dx - 0.5 && cols[x] < c) c = cols[x];
    }
    let hl = 0, hr = 0; const half = GW >> 1;
    for (let x = 0; x < half; x++) { hl += cols[x]; hr += cols[GW - 1 - x]; }
    bias = (hl - hr) / half;
    return [l / nl, c, r / nl];
  }

  // 4. looming: do the left and the right half of the middle band slide apart?
  function profile(d, w) {
    const y0 = Math.floor(H * 0.3), y1 = Math.floor(H * 0.7);
    for (let x = 0; x < W; x++) {
      let s = 0, n = 0;
      for (let y = y0; y < y1; y += 2) { const i = (ys[y] * w + xs[x]) * 4; s += (d[i] * 77 + d[i + 1] * 150 + d[i + 2] * 29) >> 8; n++; }
      prof[x] = s / n;
    }
  }
  function shift(x0, x1) {
    let lo = 255, hi = 0;
    for (let x = x0; x < x1; x++) { const v = profPrev[x]; if (v < lo) lo = v; if (v > hi) hi = v; }
    if (hi - lo < 12) return 0;                               // nothing to hold on to
    let best = 0, bestS = Infinity;
    for (const s of [0, -1, 1, -2, 2, -3, 3, -4, 4, -5, 5, -6, 6]) {     // nearest first: a tie means "no shift"
      let sad = 0;
      for (let x = x0; x < x1; x++) { const q = x - s; sad += Math.abs(prof[x] - profPrev[q < 0 ? 0 : q >= W ? W - 1 : q]); }
      if (sad < bestS - 1e-6) { bestS = sad; best = s; }
    }
    return best;
  }

  // 5. colour target
  function sampleTarget(d, w, tap) {
    const cx = clamp(Math.round(tap.x * (W - 1)), 2, W - 3), cy = clamp(Math.round(tap.y * (H - 1)), 2, H - 3);
    let r = 0, g = 0, b = 0;
    for (let y = cy - 2; y <= cy + 2; y++) for (let x = cx - 2; x <= cx + 2; x++) { const i = (ys[y] * w + xs[x]) * 4; r += d[i]; g += d[i + 1]; b += d[i + 2]; }
    setTargetColor([r / 25, g / 25, b / 25]);
    lastTarget = { gx: cx / CS, gy: cy / CS };
  }
  function setTargetColor(rgb) {
    const [r, g, b] = rgb, s = r + g + b + 1e-6, mx = Math.max(r, g, b), mn = Math.min(r, g, b);
    target = { rn: r / s, gn: g / s, sum: s, sat: mx ? (mx - mn) / mx : 0, rgb: [Math.round(r), Math.round(g), Math.round(b)] };
    lastTarget = null; lostFrames = 0;
  }
  function findTarget(d, w) {
    const grey = target.sat < 0.12;                 // a grey or white target has no colour to hold on to: match brightness too
    const tc = grey ? cfg.targetTol * 0.5 : cfg.targetTol, lo = target.sum * (grey ? 0.7 : 0.4), hi = target.sum * (grey ? 1.4 : 2.4);
    tCount.fill(0); tSeen.fill(0);
    for (let y = 0; y < GH * CS; y++) {
      const row = ys[y] * w, gy = (y / CS) | 0;
      for (let x = 0; x < GW * CS; x++) {
        const i = (row + xs[x]) * 4, s = d[i] + d[i + 1] + d[i + 2];
        if (s < 36 || s < lo || s > hi) continue;
        if (Math.abs(d[i] / s - target.rn) < tc && Math.abs(d[i + 1] / s - target.gn) < tc) tCount[gy * GW + ((x / CS) | 0)]++;
      }
    }
    const need = (CS * CS * 0.35) | 0;
    let best = null;
    for (let c0 = 0; c0 < N; c0++) {
      if (tSeen[c0] || tCount[c0] <= need) continue;
      let head = 0, tail = 0, px = 0, sx = 0, sy = 0;
      queue[tail++] = c0; tSeen[c0] = 1;
      while (head < tail) {
        const c = queue[head++], x = c % GW, y = (c / GW) | 0, n = tCount[c];
        px += n; sx += n * (x + 0.5); sy += n * (y + 0.5);
        if (x > 0 && !tSeen[c - 1] && tCount[c - 1] > need) { tSeen[c - 1] = 1; queue[tail++] = c - 1; }
        if (x < GW - 1 && !tSeen[c + 1] && tCount[c + 1] > need) { tSeen[c + 1] = 1; queue[tail++] = c + 1; }
        if (y > 0 && !tSeen[c - GW] && tCount[c - GW] > need) { tSeen[c - GW] = 1; queue[tail++] = c - GW; }
        if (y < GH - 1 && !tSeen[c + GW] && tCount[c + GW] > need) { tSeen[c + GW] = 1; queue[tail++] = c + GW; }
      }
      const gx = sx / px, gy = sy / px;
      const far = lastTarget ? Math.hypot(gx - lastTarget.gx, gy - lastTarget.gy) : 0;
      const score = px - far * CS * 2;                 // big, and near where it was
      if (!best || score > best.score) best = { score, px, gx, gy };
    }
    if (!best || best.px < 10) {
      if (++lostFrames > 15) lastTarget = null;        // after 1.5 s take the biggest blob wherever it is
      return { x: lastTarget ? (lastTarget.gx / GW) * 2 - 1 : 0, y: lastTarget ? (lastTarget.gy / GH) * 2 - 1 : 0, size: 0, seen: false };
    }
    lostFrames = 0; lastTarget = { gx: best.gx, gy: best.gy };
    return { x: +((best.gx / GW) * 2 - 1).toFixed(3), y: +((best.gy / GH) * 2 - 1).toFixed(3), size: +(Math.sqrt(best.px * 4 / Math.PI) / W).toFixed(3), seen: true };    // width of a disc with as many pixels
  }

  function process(rgba, w, h, opts = {}) {
    const t = opts.t != null ? opts.t : (last.t || 0) + 100;
    if (!rgba || !w || !h || rgba.length < w * h * 4) { last = { ...blank(t), stale: true }; return last; }
    mapSize(w, h);
    const lum = cells(rgba, w);
    const dark = lum.mean < cfg.darkMean || (lum.mean < cfg.dimMean && lum.std < cfg.dimStd);

    // motion: how much the picture changed since the last frame
    let motion = 0;
    if (havePrev) { let s = 0; for (let c = 0; c < N; c++) s += Math.abs(cY[c] - prevY[c]); motion = clamp(s / N / 32, 0, 1); }
    prevY.set(cY); havePrev = true;
    const sw = prof; prof = profPrev; profPrev = sw;              // profPrev = last frame's, prof = to fill
    profile(rgba, w);
    let looming = 0, approaching = false;
    if (haveProf && !dark) {
      const e = shift(Math.floor(W * 0.5), Math.floor(W * 0.88)) - shift(Math.floor(W * 0.12), Math.floor(W * 0.5));
      expand += (e - expand) * 0.5;
      approachN = expand > 0.8 && motion > 0.004 ? approachN + 1 : 0;
      looming = clamp(expand / 4, 0, 1); approaching = approachN >= 2;
    } else { expand = 0; approachN = 0; }
    haveProf = true;

    // exposure: move the floor model along with a change of the whole picture. A hand closing over the lens looks
    // like that too for a frame or two, so what was followed in the last second is taken back when it ends in the dark.
    // Only a model that fitted the floor a frame ago is moved: one that did not fit has nothing to follow.
    const gain = globalGain();
    if (dark) { for (const q of gains) if (t - q.t <= 1000 && ready) scaleModel(1 / q.g); gains = []; stripOk = false; }
    else if (gain !== 1 && ready && stripOk) { scaleModel(gain); gains.push({ t, g: gain }); if (gains.length > 12) gains.shift(); }

    if (dark) {
      free = [0, 0, 0]; haveFree = false; blocked = true; cols.fill(0);
      last = { t, ready, learning: !ready, dark: true, stale: false, brightness: +lum.mean.toFixed(1), free: [0, 0, 0], blocked: true, close: true,
        floorChanged: false, columns: cols, gridW: GW, motion: +motion.toFixed(3), looming: 0, approaching: false, target: target ? { x: 0, y: 0, size: 0, seen: false } : null };
      return last;
    }

    // floor model
    const s = strip();
    const even = s[4] < 22 && s[5] < 9 && s[6] < 9;                // no edge running through the strip
    let floorChanged = false;
    if (!ready) {
      if (even && !looksLikeWall(s)) {
        learnN++;
        for (let k = 0; k < 4; k++) { mu[k] += (s[k] - mu[k]) / learnN; sd[k] += (s[4 + k] - sd[k]) / learnN; }
        if (learnN >= cfg.learnFrames) { ready = true; for (let k = 0; k < 4; k++) sd[k] = Math.max(sd[k], k === 0 ? 4 : k === 3 ? 1.5 : 2); }
      } else { learnN = 0; mu.fill(0); sd.fill(0); }
    }
    let raw = [0, 0, 0];
    if (ready) {
      const hz = clamp(Math.round(GH * (opts.horizon != null ? opts.horizon : cfg.horizon)), 2, GH - 4);
      raw = columns(hz);
      const stripIsFloor = matches(s[0], s[1], s[2], s[3]);
      floorChanged = !stripIsFloor; stripOk = stripIsFloor;
      // follow slow changes of light, but never while something stands on the strip or the way is closed
      if (stripIsFloor && even && !blocked && raw[1] > cfg.blockOff) {
        for (let k = 0; k < 4; k++) {
          mu[k] += (s[k] - mu[k]) * cfg.adapt;
          sd[k] = Math.max(sd[k] + (s[4 + k] - sd[k]) * cfg.adapt, k === 0 ? 4 : k === 3 ? 1.5 : 2);
        }
      }
    } else cols.fill(0);

    // smooth: fall fast, rise slower; blocked with hysteresis
    if (!haveFree) { free = raw.slice(); haveFree = ready; }
    else for (let i = 0; i < 3; i++) free[i] += (raw[i] - free[i]) * (raw[i] < free[i] ? 0.8 : 0.45);
    if (!ready) blocked = true;
    else if (blocked) { if (free[1] > cfg.blockOff) blocked = false; } else if (free[1] < cfg.blockOn) blocked = true;

    if (pendingTap) { sampleTarget(rgba, w, pendingTap); pendingTap = null; }
    last = { t, ready, learning: !ready, dark: false, stale: false, brightness: +lum.mean.toFixed(1),
      free: free.map(v => +v.toFixed(3)), blocked, close: ready ? free[1] < cfg.close : true, bias: ready ? +bias.toFixed(3) : 0, floorChanged, columns: cols, gridW: GW,
      motion: +motion.toFixed(3), looming: +looming.toFixed(3), approaching, target: target ? findTarget(rgba, w) : null };
    return last;
  }

  return {
    width: W, height: H, gridW: GW, gridH: GH, config: cfg,
    process,
    // the last result, marked stale when it is older than `maxAge` ms at time `now`
    read(now, maxAge = 300) { return now - last.t > maxAge ? { ...last, stale: true } : last; },
    setTarget(x, y) { pendingTap = { x: clamp(+x || 0, 0, 1), y: clamp(+y || 0, 0, 1) }; },   // 0..1 across and down the picture
    setTargetColor,
    clearTarget() { target = null; pendingTap = null; lastTarget = null; },
    targetColor: () => (target ? target.rgb.slice() : null),
    hasTarget: () => !!(target || pendingTap),
    // forget the floor and learn it again from the next frames (new room, new light)
    relearnFloor() { gains = []; stripOk = false; ready = false; learnN = 0; mu.fill(0); sd.fill(0); haveFree = false; blocked = true; },
    floorModel: () => ({ ready, mean: Array.from(mu), spread: Array.from(sd) }),
    isFloorCell: (gx, gy) => isFloor[gy * GW + gx] > 0,
  };
}

// ---------------------------------------------------------------------------------------------- is the camera alive?
// Pure, so node can test it.
//   watch.pixels(rgba, now)  the pixels of a grab: true when they differ from the grab before. A camera sensor is
//                            never noise free, so the very same pixels again and again mean the picture froze.
//   watch.stale(now)         no new picture for `frozenMs`
//   watch.presented(now)     the browser showed a new video frame (requestVideoFrameCallback): kept for the record only
// The pixel test is the only judge, and every step grabs. It trusts no clock or counter of the video element, which
// browsers keep differently for a live camera. The frame callback was tried as the judge and as a "nothing new, skip
// this grab" hint, and measured worse both ways (headless Chrome, busy machine): it is tied to the browser painting,
// went quiet for up to 0.8 s while the camera kept delivering, and often fired only after the new frame could already
// be drawn, so trusting it made fresh pictures look stale. It now only measures the longest gap between frames.
// With steps 100 ms apart a frozen or stopped picture is flagged 200 to 300 ms after its last new frame showed. A
// camera slower than about 6 pictures a second reads as stale now and then: too slow to drive by.
export function createFrameWatch({ frozenMs = 190 } = {}) {
  let hash = null, changeT = -1e9, frameT = -1e9, frames = 0, maxGap = 0;
  return {
    presented(now) { if (frames > 3 && now - frameT < 1000) maxGap = Math.max(maxGap, now - frameT); frames++; frameT = now; },
    counting: (now) => frames > 0 && now - frameT < 1000,
    pixels(rgba, now) {
      const u = new Uint32Array(rgba.buffer, rgba.byteOffset, rgba.byteLength >> 2);
      let h = 2166136261;
      for (let i = 0; i < u.length; i++) h = Math.imul(h ^ u[i], 16777619);
      if (h === hash) return false;
      hash = h; changeT = now;
      return true;
    },
    stale: (now) => now - changeT > frozenMs,
    reset() { hash = null; changeT = -1e9; frameT = -1e9; frames = 0; maxGap = 0; },
    get frames() { return frames; }, get maxGapMs() { return Math.round(maxGap); },
  };
}

// ---------------------------------------------------------------------------------------------- browser part
// Draw a <video> or <canvas> (sw x sh) into a W x H canvas context so that it fills it, cropping the longer side
// around the middle. `turn` (0, 90, 180, 270) turns the picture clockwise first. It never mirrors.
//
// Which way is left? The picture a camera sends is what you would see looking the way the camera looks; a browser
// mirrors a front camera only when it SHOWS it as a selfie preview, never in the frames a page draws. So for any
// camera that looks where the robot drives (the phone docked with screen and front camera facing forward, or
// turned round with the rear camera), left in the picture is the robot's left, as long as the picture is upright.
// The browser keeps it upright by turning the frames with the phone (640 x 480 on its side, 480 x 640 upright).
// Only a rotation-locked phone needs `turn`.
export function drawCover(g, source, sw, sh, W, H, turn = 0) {
  const q = ((Math.round((+turn || 0) / 90) % 4) + 4) % 4;
  if (!q) { const k = Math.max(W / sw, H / sh), cw = W / k, ch = H / k; g.drawImage(source, (sw - cw) / 2, (sh - ch) / 2, cw, ch, 0, 0, W, H); return; }
  const k = Math.max(W / (q & 1 ? sh : sw), H / (q & 1 ? sw : sh));
  g.save(); g.translate(W / 2, H / 2); g.rotate(q * Math.PI / 2); g.scale(k, k); g.drawImage(source, -sw / 2, -sh / 2, sw, sh); g.restore();
}

// Copies the current picture of a <video> or <canvas> into a small canvas and runs process() on it.
//   const eye = createEye({ width: 160, height: 120 });
//   const r = eye.look(source, now, { frameT, turn });   // frameT: when a canvas source was last drawn (ms)
// A camera <video> is judged by createFrameWatch(): it turns `stale` within 300 ms when its frames stop or the
// picture freezes, and at once when it is paused or its track is muted or ended (r.stopped says it was one of those).
// eye.stats: frames processed, ms to grab and to process one (running means), the longest gap between frames.
export function createEye(options = {}) {
  const perception = createPerception(options);
  const W = perception.width, H = perception.height, watch = createFrameWatch(options.watch);
  let canvas = null, c2d = null, watched = null;
  const stats = { frames: 0, grabMs: 0, processMs: 0, grabMaxMs: 0, processMaxMs: 0, sourceW: 0, sourceH: 0, byFrames: false, maxGapMs: 0 };
  const clock = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());
  const mean = (k, v) => { stats[k] = stats.frames > 1 ? stats[k] + (v - stats[k]) * 0.05 : v; if (stats.frames > 5 && v > stats[k.replace('Ms', 'MaxMs')]) stats[k.replace('Ms', 'MaxMs')] = v; };
  function surface() {
    if (!canvas) {
      canvas = document.createElement('canvas'); canvas.width = W; canvas.height = H;
      c2d = canvas.getContext('2d', { willReadFrequently: true });
    }
    return c2d;
  }
  function follow(video) {               // count the frames this element shows (for stats.maxGapMs only)
    if (watched === video) return;
    watched = video; watch.reset();
    if (typeof video.requestVideoFrameCallback !== 'function') return;
    const onFrame = () => { if (watched !== video) return; watch.presented(clock()); video.requestVideoFrameCallback(onFrame); };
    video.requestVideoFrameCallback(onFrame);
  }
  function look(source, now, opts = {}) {
    if (!source) return { ...perception.read(now), stale: true, noSource: true };
    const isVideo = typeof HTMLVideoElement !== 'undefined' && source instanceof HTMLVideoElement;
    const sw = isVideo ? source.videoWidth : source.width, sh = isVideo ? source.videoHeight : source.height;
    if (!sw || !sh || (isVideo && source.readyState < 2)) return { ...perception.read(now), stale: true, noSource: true };
    const old = () => { const r = perception.read(now); return r.stale ? r : { ...r, stale: true }; };
    if (isVideo) {
      follow(source);
      const track = source.srcObject && source.srcObject.getVideoTracks ? source.srcObject.getVideoTracks()[0] : null;
      if ((track && (track.readyState !== 'live' || track.muted)) || source.paused || source.ended) return { ...old(), stopped: true };
    }
    const g = surface(), t0 = clock();
    try { drawCover(g, source, sw, sh, W, H, isVideo ? opts.turn : 0); } catch { return { ...perception.read(now), stale: true, noSource: true }; }
    const img = g.getImageData(0, 0, W, H), t1 = clock();
    let frameT = opts.frameT != null ? opts.frameT : now;
    if (isVideo) {
      frameT = now;
      const changed = watch.pixels(img.data, now);
      stats.byFrames = watch.counting(now); stats.maxGapMs = watch.maxGapMs;
      if (watch.stale(now)) return old();
      if (!changed) return perception.read(now);
    }
    const r = perception.process(img.data, W, H, { t: frameT, imu: opts.imu, horizon: opts.horizon });
    stats.frames++; stats.sourceW = sw; stats.sourceH = sh; mean('grabMs', t1 - t0); mean('processMs', clock() - t1);
    return now - frameT > 300 ? { ...r, stale: true } : r;
  }
  return { perception, look, stats, watch, get canvas() { surface(); return canvas; } };
}
