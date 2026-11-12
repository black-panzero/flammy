// The phone's own sensors for Flamy Face (face.html): motion, attitude and compass, camera, microphone level,
// location, battery where the browser has it. `enable()` must run inside a tap: iOS only shows its permission
// prompts from a user gesture, and only on a secure (https) page. Readings go to Studio as `sensors` (10 Hz) and
// camera frames as `frame`; Studio keeps them in memory only.
const G = 9.80665;
const r = (v, n = 2) => (v == null || !Number.isFinite(v) ? null : +v.toFixed(n));

export function createSensors({ send, onChange = () => {}, onReact = () => {} }) {
  const status = { motion: 'off', camera: 'off', mic: 'off', location: 'off', battery: 'off', speech: 'off' };
  const secure = window.isSecureContext === true;
  const S = { on: false, facing: 'user', react: true };
  try { S.facing = localStorage.getItem('face.cam') === 'environment' ? 'environment' : 'user'; S.react = localStorage.getItem('face.react') !== '0'; } catch { /* private window */ }
  let motion = null, att = null, geo = null, battery = null, mic = null;
  let stream = null, video = null, shot = null, audioCtx = null, analyser = null, micBuf = null, micStream = null;
  let geoWatch = null, sendTimer = 0, camTimer = 0, encoding = false, frames = [], camSize = null;
  const set = (k, v) => { if (status[k] !== v) { status[k] = v; onChange(); } };
  const why = (e) => (e && (e.name === 'NotAllowedError' || e.name === 'SecurityError' || e.code === 1) ? 'denied' : 'unavailable');

  // ---- motion + attitude. iOS asks once per page load; the two requests must start inside the tap.
  let shakes = [], fallSince = 0, lastReact = 0;
  function react(expr, ms) { const t = performance.now(); if (!S.react || t - lastReact < 4000) return; lastReact = t; onReact(expr, ms); }
  function onMotion(e) {
    const g = e.accelerationIncludingGravity, a = e.acceleration, rr = e.rotationRate;
    if (!g || g.x == null) return;
    const ua = a && a.x != null ? Math.hypot(a.x, a.y, a.z) : null;
    motion = { ax: r(g.x / G, 3), ay: r(g.y / G, 3), az: r(g.z / G, 3), gx: r(rr?.beta, 1), gy: r(rr?.gamma, 1), gz: r(rr?.alpha, 1),
      shake: r(ua == null ? null : ua / G, 2), hz: e.interval ? Math.round(1 / (e.interval > 1 ? e.interval / 1000 : e.interval)) : null };
    set('motion', 'on');
    const t = performance.now();
    if (ua != null && ua > 14) { if (!shakes.length || t - shakes[shakes.length - 1] > 90) shakes.push(t); shakes = shakes.filter(x => t - x < 1000); if (shakes.length >= 3) { shakes = []; react('dizzy', 3000); } }
    if (Math.hypot(g.x, g.y, g.z) < 2.5) { if (!fallSince) fallSince = t; else if (t - fallSince > 120) { fallSince = 0; react('scared', 2500); } } else fallSince = 0;
  }
  function onOrient(e) {
    if (e.beta == null) return;
    const head = e.webkitCompassHeading != null ? e.webkitCompassHeading : (e.absolute && e.alpha != null ? (360 - e.alpha) % 360 : null);
    att = { alpha: r(e.alpha, 1), beta: r(e.beta, 1), gamma: r(e.gamma, 1), heading: r(head, 1), heading_acc: r(e.webkitCompassAccuracy, 0) };
  }
  function askMotion() {
    if (typeof DeviceMotionEvent === 'undefined') { set('motion', 'unavailable'); return Promise.resolve(); }
    if (!secure) { set('motion', 'needs https'); return Promise.resolve(); }
    const asks = [DeviceMotionEvent, typeof DeviceOrientationEvent !== 'undefined' ? DeviceOrientationEvent : null]
      .map(E => (E && typeof E.requestPermission === 'function' ? E.requestPermission().catch(() => 'denied') : Promise.resolve('granted')));
    return Promise.all(asks).then(([m]) => {
      if (m !== 'granted') { set('motion', 'denied'); return; }
      addEventListener('devicemotion', onMotion); addEventListener('deviceorientation', onOrient);
      if (status.motion !== 'on') set('motion', 'waiting');     // a desktop browser grants it and never sends an event
    });
  }

  // ---- camera + microphone
  async function askMedia() {
    if (!navigator.mediaDevices?.getUserMedia) { const v = secure ? 'unavailable' : 'needs https'; set('camera', v); set('mic', v); return; }
    const vid = { facingMode: S.facing, width: { ideal: 640 }, height: { ideal: 480 }, frameRate: { ideal: 15 } };
    const aud = { echoCancellation: false, noiseSuppression: false, autoGainControl: false };
    let both = null;
    try { both = await navigator.mediaDevices.getUserMedia({ video: vid, audio: aud }); } catch { /* ask for each alone below */ }
    try { startCamera(both ? new MediaStream(both.getVideoTracks()) : await navigator.mediaDevices.getUserMedia({ video: vid })); } catch (e) { set('camera', why(e)); }
    try { startMic(both ? new MediaStream(both.getAudioTracks()) : await navigator.mediaDevices.getUserMedia({ audio: aud })); } catch (e) { set('mic', why(e)); }
  }
  function startCamera(s) {
    if (!s.getVideoTracks().length) throw new Error('no camera');
    stream = s;
    if (!video) {
      video = document.createElement('video'); video.muted = true; video.playsInline = true; video.setAttribute('playsinline', ''); video.autoplay = true;
      video.style.cssText = 'position:fixed;left:0;top:0;width:2px;height:2px;opacity:0;pointer-events:none';   // iOS stops a display:none video
      document.body.append(video);
      shot = document.createElement('canvas');
    }
    video.srcObject = s; video.play().catch(() => {});
    set('camera', 'on');
    clearInterval(camTimer); camTimer = setInterval(grab, 150);
  }
  function grab() {
    if (encoding || !video || video.readyState < 2 || document.visibilityState !== 'visible') return;
    const vw = video.videoWidth, vh = video.videoHeight; if (!vw || !vh) return;
    const k = Math.min(1, 480 / Math.max(vw, vh)), w = Math.round(vw * k), h = Math.round(vh * k);
    if (shot.width !== w || shot.height !== h) { shot.width = w; shot.height = h; }
    shot.getContext('2d').drawImage(video, 0, 0, w, h);
    encoding = true;
    shot.toBlob((blob) => {
      if (!blob) { encoding = false; return; }
      const fr = new FileReader();
      fr.onloadend = () => {
        encoding = false;
        const b64 = String(fr.result || '').split(',')[1];
        if (b64 && send({ type: 'frame', jpeg_b64: b64, w, h, camera: S.facing === 'user' ? 'front' : 'rear' }, true)) {
          const t = performance.now(); frames.push(t); frames = frames.filter(x => t - x < 1000); camSize = { w, h };
        }
      };
      fr.readAsDataURL(blob);
    }, 'image/jpeg', 0.55);
  }
  let micAvg = -60;
  function startMic(s) {
    if (!s.getAudioTracks().length) throw new Error('no microphone');
    micStream = s;
    const AC = window.AudioContext || window.webkitAudioContext; if (!AC) throw new Error('no audio');
    audioCtx = audioCtx || new AC(); audioCtx.resume?.().catch(() => {});
    analyser = audioCtx.createAnalyser(); analyser.fftSize = 1024; micBuf = new Float32Array(analyser.fftSize);
    audioCtx.createMediaStreamSource(s).connect(analyser);     // not connected to the speaker: no feedback
    set('mic', 'on');
  }
  function readMic() {
    if (!analyser) return;
    analyser.getFloatTimeDomainData(micBuf);
    let sum = 0; for (let i = 0; i < micBuf.length; i++) sum += micBuf[i] * micBuf[i];
    const db = Math.max(-90, 10 * Math.log10(sum / micBuf.length + 1e-12));
    if (db > -14 && db - micAvg > 22) react('surprised', 1600);
    micAvg += (db - micAvg) * 0.08;
    mic = { db: r(db, 1), level: r(Math.max(0, Math.min(1, (db + 60) / 60)), 3) };
  }

  // ---- location, battery, speech
  function askLocation() {
    if (!navigator.geolocation) { set('location', secure ? 'unavailable' : 'needs https'); return; }
    if (!secure) { set('location', 'needs https'); return; }
    set('location', 'waiting');
    geoWatch = navigator.geolocation.watchPosition((p) => {
      const c = p.coords; set('location', 'on');
      geo = { lat: r(c.latitude, 6), lon: r(c.longitude, 6), acc: r(c.accuracy, 1), alt: r(c.altitude, 1), speed: r(c.speed, 2), heading: r(c.heading, 1) };
    }, (e) => set('location', why(e)), { enableHighAccuracy: true, maximumAge: 2000, timeout: 20000 });
  }
  async function askBattery() {
    if (!navigator.getBattery) { set('battery', 'unavailable'); return; }      // Safari has no battery API
    try { const b = await navigator.getBattery(); const up = () => { battery = { level: r(b.level, 2), charging: !!b.charging }; }; up(); b.onlevelchange = b.onchargingchange = up; set('battery', 'on'); }
    catch { set('battery', 'unavailable'); }
  }
  function primeSpeech() {
    if (!('speechSynthesis' in window)) { set('speech', 'unavailable'); return; }
    try { const u = new SpeechSynthesisUtterance(' '); u.volume = 0; speechSynthesis.speak(u); set('speech', 'on'); } catch { set('speech', 'unavailable'); }   // unlocks speaking later without a tap
  }
  function say(text) {
    if (!('speechSynthesis' in window) || !text) return false;
    try { speechSynthesis.cancel(); const u = new SpeechSynthesisUtterance(String(text).slice(0, 500)); u.rate = 1.02; u.pitch = 1.25; speechSynthesis.speak(u); return true; } catch { return false; }
  }

  function tick() {
    readMic();
    const so = screen.orientation;
    const msg = { type: 'sensors', status: { ...status }, screen: { w: innerWidth, h: innerHeight, angle: so ? so.angle : (window.orientation ?? null), visible: document.visibilityState === 'visible' },
      net: { online: navigator.onLine, type: navigator.connection?.effectiveType ?? null } };
    if (motion) msg.motion = motion; if (att) msg.att = att; if (mic) msg.mic = mic; if (geo) msg.geo = geo; if (battery) msg.battery = battery;
    if (status.camera === 'on') { const t = performance.now(); msg.camera = { facing: S.facing === 'user' ? 'front' : 'rear', fps: frames.filter(x => t - x < 1000).length, w: camSize?.w ?? null, h: camSize?.h ?? null }; }
    send(msg);
  }

  // Called from a tap. Starts every permission request it can while the tap still counts.
  function enable() {
    S.on = true; try { localStorage.setItem('face.sensors', '1'); } catch { /* private window */ }
    const m = askMotion();          // first: iOS needs these inside the gesture
    primeSpeech();
    const AC = window.AudioContext || window.webkitAudioContext; if (AC && !audioCtx) { try { audioCtx = new AC(); } catch { /* no audio */ } }
    const rest = (async () => { await m; await askMedia(); askLocation(); await askBattery(); })();
    clearInterval(sendTimer); sendTimer = setInterval(tick, 100);
    onChange();
    return rest;
  }
  function disable() {
    S.on = false; try { localStorage.setItem('face.sensors', '0'); } catch { /* private window */ }
    removeEventListener('devicemotion', onMotion); removeEventListener('deviceorientation', onOrient);
    clearInterval(sendTimer); clearInterval(camTimer);
    for (const s of [stream, micStream]) s?.getTracks().forEach(t => t.stop());
    stream = micStream = analyser = null; motion = att = geo = mic = null;
    if (geoWatch != null) navigator.geolocation.clearWatch(geoWatch); geoWatch = null;
    for (const k in status) status[k] = 'off';
    send({ type: 'sensors', status: { ...status } });
    onChange();
  }
  async function setFacing(f) {
    S.facing = f === 'environment' ? 'environment' : 'user'; try { localStorage.setItem('face.cam', S.facing); } catch { /* private window */ }
    if (stream) {
      stream.getTracks().forEach(t => t.stop()); stream = null;
      try { startCamera(await navigator.mediaDevices.getUserMedia({ video: { facingMode: S.facing, width: { ideal: 640 }, height: { ideal: 480 } } })); } catch (e) { set('camera', why(e)); }
    }
    onChange();
  }
  function setReact(on) { S.react = !!on; try { localStorage.setItem('face.react', on ? '1' : '0'); } catch { /* private window */ } onChange(); }
  const wanted = () => { try { return localStorage.getItem('face.sensors') === '1'; } catch { return false; } };
  // `video`: the camera stream's <video> (null until the camera is on); `read()`: the latest readings, for code on
  // the phone itself (the autopilot) that should not wait for a round trip through Studio
  return { status, secure, state: S, enable, disable, setFacing, setReact, say, wanted,
    get video() { return stream ? video : null; },
    read: () => ({ motion, att, mic, geo, battery, camera: stream ? { facing: S.facing === 'user' ? 'front' : 'rear', w: video?.videoWidth || 0, h: video?.videoHeight || 0 } : null }) };
}
