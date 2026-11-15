// Command line side of clips.mjs, for ../camera_e2e.py (which turns the frames into video files with PIL):
//   node make_clips.mjs list                           the scenarios, as JSON
//   node make_clips.mjs raw <id> [width height fps]    every frame as raw RGB bytes on stdout (default 640 480 15),
//                                                      each stamped with its frame number
//   node make_clips.mjs eval <id> <records.json>       run the checks of clip_checks.mjs over what a browser saw
import { readFileSync } from 'node:fs';
import { SCENARIOS, scenario, stamp, CLIP_FPS } from './clips.mjs';
import { evaluate } from './clip_checks.mjs';

const [cmd, id, ...rest] = process.argv.slice(2);
if (cmd === 'list') {
  console.log(JSON.stringify(SCENARIOS.map(s => ({ id: s.id, family: s.family, kind: s.kind, title: s.title, seconds: s.seconds, mode: s.mode,
    tap: s.tap ? s.tap(0.6) : null, window: s.truth.window || null }))));
} else if (cmd === 'raw') {
  const s = scenario(id); if (!s) { console.error(`no scenario ${id}`); process.exit(2); }
  const W = +rest[0] || 640, H = +rest[1] || 480, fps = +rest[2] || CLIP_FPS, n = Math.round(s.seconds * fps);
  const out = { data: new Uint8ClampedArray(W * H * 4), width: W, height: H }, rgb = Buffer.alloc(W * H * 3);
  const write = (buf) => new Promise((res) => { if (process.stdout.write(buf)) res(); else process.stdout.once('drain', res); });
  for (let i = 0; i < n; i++) {
    // a frozen picture is the very same frame again, stamp and all: the number stands still, then jumps on
    const fw = s.kind === 'frozen' ? s.truth.window : null, held = fw && i / fps >= fw[0] && i / fps < fw[1];
    s.render(i / fps, out); stamp(out, held ? Math.round(fw[0] * fps) : i);
    for (let p = 0, q = 0; p < W * H * 4; p += 4, q += 3) { rgb[q] = out.data[p]; rgb[q + 1] = out.data[p + 1]; rgb[q + 2] = out.data[p + 2]; }
    await write(Buffer.from(rgb));
  }
} else if (cmd === 'eval') {
  const s = scenario(id); if (!s) { console.error(`no scenario ${id}`); process.exit(2); }
  console.log(JSON.stringify(evaluate(s, JSON.parse(readFileSync(rest[0], 'utf8')))));
} else {
  console.error('usage: node make_clips.mjs list | raw <id> [w h fps] | eval <id> <records.json>'); process.exit(2);
}
