// Phone camera panel: decodes phone_frame JPEGs and draws minimal detection brackets.
import { store } from '../store.js';
import { onFrame, fitCanvas, token } from '../frame.js';

export function cameraView(canvas, { onStats } = {}) {
  let img = null, pending = null, dets = [], dirty = true, lastW = 0, frames = [];
  const offStore = store.on('frame', (f) => {
    if (!f?.jpeg_b64 || pending) return; // drop frames while decoding; never queue
    const im = new Image();
    pending = im;
    im.onload = () => { img = im; dets = f.detections || []; pending = null; dirty = true; const t = performance.now(); frames.push(t); while (frames.length && frames[0] < t - 1000) frames.shift(); onStats?.({ w: f.w || im.naturalWidth, h: f.h || im.naturalHeight, fps: frames.length }); };
    im.onerror = () => { pending = null; };
    im.src = 'data:image/jpeg;base64,' + f.jpeg_b64;
  });
  const offFrame = onFrame(() => {
    if (!canvas.isConnected || canvas.offsetParent === null) return;
    const r = canvas.getBoundingClientRect();
    if (!dirty && r.width === lastW) return;
    dirty = false; lastW = r.width;
    const f = fitCanvas(canvas); if (!f || !img) return;
    const { ctx, w, h } = f;
    ctx.fillStyle = token('--scope'); ctx.fillRect(0, 0, w, h);
    const iw = img.naturalWidth, ih = img.naturalHeight;
    const sc = Math.min(w / iw, h / ih), dw = iw * sc, dh = ih * sc, ox = (w - dw) / 2, oy = (h - dh) / 2;
    ctx.drawImage(img, ox, oy, dw, dh);
    ctx.lineWidth = 1.5; ctx.lineCap = 'round';
    ctx.font = `500 11px ${token('--font')}`; ctx.textBaseline = 'middle';
    for (const d of dets) {
      const [bx, by, bw, bh] = d.box;
      const x = ox + Math.max(0, bx) * dw, y = oy + Math.max(0, by) * dh;
      const x2 = ox + Math.min(1, bx + bw) * dw, y2 = oy + Math.min(1, by + bh) * dh;
      const L = Math.min(14, (x2 - x) / 3, (y2 - y) / 3);
      ctx.strokeStyle = 'rgba(255,244,232,.92)';
      ctx.beginPath();
      ctx.moveTo(x, y + L); ctx.lineTo(x, y); ctx.lineTo(x + L, y);
      ctx.moveTo(x2 - L, y); ctx.lineTo(x2, y); ctx.lineTo(x2, y + L);
      ctx.moveTo(x2, y2 - L); ctx.lineTo(x2, y2); ctx.lineTo(x2 - L, y2);
      ctx.moveTo(x + L, y2); ctx.lineTo(x, y2); ctx.lineTo(x, y2 - L);
      ctx.stroke();
      const label = `${d.label}  ${Math.round(d.conf * 100)}%`;
      const tw = ctx.measureText(label).width + 12;
      const ly = y - 22 < oy ? y + 4 : y - 22;
      ctx.fillStyle = 'rgba(12,12,13,.72)';
      ctx.beginPath(); ctx.roundRect(x, ly, tw, 18, 5); ctx.fill();
      ctx.fillStyle = '#FFF4E8'; ctx.fillText(label, x + 6, ly + 9.5);
    }
  });
  return () => { offStore(); offFrame(); };
}
