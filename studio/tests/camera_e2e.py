"""The camera path of the phone Autopilot, end to end, in a real browser with a fake camera.

    python3 studio/tests/camera_e2e.py                 every clip, then the extra checks; prints a pass/fail table
    python3 studio/tests/camera_e2e.py --only ball     only clips whose name contains "ball"
    python3 studio/tests/camera_e2e.py --extras-only   only the checks that are not clips (stopped camera, tap, turn, ...)
    python3 studio/tests/camera_e2e.py --keep          keep the video files (about 6 MB each) instead of deleting them

What it does, for each scenario of tests/js/clips.mjs:
  1. node draws the frames (seeded, so the same every time), PIL packs them as JPEGs into an .mjpeg file in a
     scratch folder (default: <system temp>/perceptx_camera_clips, never inside the repository);
  2. headless Chrome starts with that file as its camera (--use-file-for-fake-video-capture) and opens the phone
     app on Studio's https address like an iPhone on its side would;
  3. sensors are switched on in Settings with a real tap, the Autopilot tab is opened, "Camera" is chosen, and
     Explore or Follow runs for one pass of the clip against the virtual robot;
  4. every step of the autopilot is recorded from the page (what it saw, what it commanded, what it said) with the
     number of the video frame it was looking at, and tests/js/clip_checks.mjs judges the recording.
The same clips run without a browser in `node --test` (tests/js/camera_clips.test.mjs).

Needs only what is already here: python3 with websockets and PIL, node, and Playwright's Chromium. It is not part of
the pytest run (it takes about ten minutes and one Chrome at a time). It starts its own Studio with the virtual robot
on spare ports unless one already answers there, and never touches the owner's Studio on 8080 / 8765 / 8443 / 8766.
"""
import argparse, asyncio, base64, glob, io, json, os, shutil, signal, ssl, subprocess, sys, tempfile, time, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
JS = os.path.join(HERE, "js")
NODE = shutil.which("node") or os.path.expanduser("~/.local/bin/node")
UA = "Mozilla/5.0 (iPhone; CPU iPhone OS 17_5 like Mac OS X) AppleWebKit/605.1.15 (KHTML, like Gecko) Version/17.5 Mobile/15E148 Safari/604.1"
AP = "document.querySelector('.ap-root').__autopilot"
FPS = 15          # distinct pictures per second in a clip; Chrome reads an .mjpeg at 30 a second, so each is written twice


def find_chrome():
    c = sorted(glob.glob(os.path.expanduser("~/.cache/ms-playwright/chromium-*/chrome-linux*/chrome")))
    for name in ("chromium", "chromium-browser", "google-chrome"):
        if shutil.which(name): c.append(shutil.which(name))
    if not c: sys.exit("no Chrome found (looked for Playwright's Chromium and chromium / google-chrome on the PATH)")
    return c[-1] if "ms-playwright" not in c[0] else [x for x in c if "ms-playwright" in x][-1]


def node(*args):
    return subprocess.check_output([NODE, os.path.join(JS, "make_clips.mjs"), *args])


def make_clip(sid, path, w=640, h=480):
    """frames from node -> JPEGs -> one .mjpeg file. Returns (frames, bytes)."""
    from PIL import Image
    p = subprocess.Popen([NODE, os.path.join(JS, "make_clips.mjs"), "raw", sid, str(w), str(h), str(FPS)], stdout=subprocess.PIPE)
    n = 0
    with open(path + ".part", "wb") as f:
        while True:
            raw = p.stdout.read(w * h * 3)
            if len(raw) < w * h * 3: break
            buf = io.BytesIO(); Image.frombytes("RGB", (w, h), raw).save(buf, "JPEG", quality=82)
            f.write(buf.getvalue()); f.write(buf.getvalue()); n += 1
    if p.wait() != 0 or not n: raise RuntimeError(f"clip {sid}: node gave no frames")
    os.replace(path + ".part", path)
    return n, os.path.getsize(path)


class Tab:
    def __init__(self, ws): self.ws, self.n, self.logs = ws, 0, []
    async def call(self, m, **pa):
        self.n += 1; n = self.n
        await self.ws.send(json.dumps({"id": n, "method": m, "params": pa}))
        while True:
            r = json.loads(await self.ws.recv())
            if r.get("method") in ("Runtime.consoleAPICalled", "Runtime.exceptionThrown"):
                if r["method"] == "Runtime.exceptionThrown" or r["params"].get("type") == "error": self.logs.append(json.dumps(r["params"])[:300])
            if r.get("id") == n:
                if "error" in r: raise RuntimeError(str(r["error"]))
                return r.get("result", {})
    async def ev(self, js, gesture=False):
        r = await self.call("Runtime.evaluate", expression=js, returnByValue=True, awaitPromise=True, userGesture=gesture)
        if "exceptionDetails" in r: raise RuntimeError(json.dumps(r["exceptionDetails"])[:500])
        return r.get("result", {}).get("value")
    async def until(self, js, timeout=8.0, step=0.1):
        end = time.monotonic() + timeout; v = None
        while time.monotonic() < end:
            v = await self.ev(js)
            if v is True: return True
            await asyncio.sleep(step)
        return v
    async def size(self, w, h):
        await self.call("Emulation.setDeviceMetricsOverride", width=w, height=h, deviceScaleFactor=2, mobile=True,
                        screenOrientation={"type": "landscapePrimary" if w > h else "portraitPrimary", "angle": 90 if w > h else 0})
    async def shot(self, path):
        img = await self.call("Page.captureScreenshot", format="png"); open(path, "wb").write(base64.b64decode(img["data"]))
    async def touch(self, x, y):
        await self.call("Input.dispatchTouchEvent", type="touchStart", touchPoints=[{"x": round(x, 1), "y": round(y, 1), "id": 1}])
        await asyncio.sleep(0.04); await self.call("Input.dispatchTouchEvent", type="touchEnd", touchPoints=[]); await asyncio.sleep(0.08)
    async def tap(self, sel, text=None):
        c = await self.ev("""((sel, txt) => { const b = [...document.querySelectorAll(sel)].filter(x => x.offsetParent !== null && (!txt || x.textContent.trim() === txt))[0];
            if (!b) return null; b.scrollIntoView({ block: 'nearest' }); const r = b.getBoundingClientRect(); return [r.left + r.width / 2, r.top + r.height / 2]; })(%s, %s)""" % (json.dumps(sel), json.dumps(text)))
        if not c: raise RuntimeError(f"tap: nothing matches {sel} {text!r}")
        await self.touch(c[0], c[1])


class Api:
    """A second /ui client: what Studio itself hears and says."""
    def __init__(self, url): self.url, self.last, self.navs, self.states = url, {}, [], []
    async def start(self):
        from websockets.asyncio.client import connect
        self.ws = await connect(self.url, max_size=None, ping_interval=None); self.task = asyncio.create_task(self._rx()); return self
    async def _rx(self):
        try:
            async for raw in self.ws:
                m = json.loads(raw); self.last[m.get("type")] = m
                if m.get("type") == "phone_nav": self.navs.append(m)
                if m.get("type") == "state": self.states.append((time.monotonic(), m.get("state_name"), m.get("x_mm"), m.get("y_mm"), m.get("cmd_v")))
        except Exception: pass
    async def send(self, **m):
        try: await self.ws.send(json.dumps(m))
        except Exception:                   # Studio dropped us (it does after a missed keepalive): come back once
            await self.start(); await asyncio.sleep(0.5); await self.ws.send(json.dumps(m))
    def st(self, k): return (self.last.get("state") or {}).get(k)
    async def until(self, fn, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                if fn(): return True
            except Exception: pass
            await asyncio.sleep(0.1)
        return False
    async def stand(self):
        """virtual robot back at its start, standing"""
        await self.send(type="arm", on=False); await asyncio.sleep(0.2)
        await self.send(type="sim", action="reset"); await asyncio.sleep(1.2)
        for _ in range(3):
            await self.send(type="arm", on=True); await asyncio.sleep(0.4); await self.send(type="mode", mode="balance")
            if await self.until(lambda: self.st("state_name") == "balancing", 8): await asyncio.sleep(1.0); return True
        return False


# In the page: read the frame number stamped on the video, record every autopilot step.
RECORDER = """(() => {
  const ap = %s, v = window.__testVideo || window.__phone.sensors.video;
  const c = document.createElement('canvas'); c.width = 128; c.height = 8; const g = c.getContext('2d', { willReadFrequently: true });
  window.__stamp = () => { g.drawImage(v, 0, 0, 128, 8, 0, 0, 128, 8); const d = g.getImageData(0, 4, 128, 1).data; let n = 0; for (let b = 0; b < 16; b++) n = n * 2 + (d[(b * 8 + 4) * 4] > 128 ? 1 : 0); return n; };
  window.__rows = [];
  ap.onTick = ({ now, seen, out, mode, line }) => { window.__rows.push({ now, frame: window.__stamp(), mode, free: seen.free.slice(), blocked: !!seen.blocked, close: !!seen.close, dark: !!seen.dark, stale: !!seen.stale,
    learning: !!seen.learning, noSource: !!seen.noSource, target: seen.target ? { x: seen.target.x, y: seen.target.y, size: seen.target.size, seen: seen.target.seen } : null,
    v: mode === 'stop' ? 0 : out.v, w: mode === 'stop' ? 0 : out.w, status: out.status, reason: out.reason, line }); };
  return true;
})()""" % AP
CLICK = "((txt) => { const b = [...document.querySelectorAll('.ap-root button')].filter(x => x.textContent.trim() === txt && !x.hidden); b.forEach(x => x.click()); return b.length; })"
INFO = f"JSON.stringify({AP}.info)"


class Run:
    def __init__(self, a):
        self.a = a; self.results = []; self.chrome = None; self.tab = None; self.studio = None; self.timing = {}
        self.sec = f"https://127.0.0.1:{a.https}"; self.api = None
        self.chrome_bin = find_chrome()

    def add(self, scenario, family, name, ok, detail=""):
        self.results.append({"scenario": scenario, "family": family, "check": name, "ok": ok, "detail": detail})
        print(f"  {'INFO' if ok is None else 'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""), flush=True)

    # ---- Studio
    def studio_up(self):
        try:
            urllib.request.urlopen(f"http://127.0.0.1:{self.a.http}/api/config", timeout=2); return True
        except Exception: return False
    def start_studio(self):
        if self.studio_up(): print(f"using the Studio already on port {self.a.http}"); return
        a = self.a; data = os.path.join(a.clips, "studio_data"); os.makedirs(data, exist_ok=True)
        self.studio = subprocess.Popen([sys.executable, "-m", "perceptx_studio", "--no-hot", "--sim", "--robot", a.robot, "--http-port", str(a.http), "--ws-port", str(a.ws),
            "--https-port", str(a.https), "--wss-port", str(a.wss), "--sim-port", str(a.sim_port), "--robot-port", str(a.sim_port - 1), "--robot-addr", "none", "--data-dir", data],
            cwd=os.path.dirname(HERE), stdout=open(os.path.join(a.clips, "studio.log"), "w"), stderr=subprocess.STDOUT)
        for _ in range(100):
            if self.studio_up(): print(f"started Studio (pid {self.studio.pid}) with the virtual {a.robot}"); return
            time.sleep(0.3)
        sys.exit("Studio did not start; see " + os.path.join(a.clips, "studio.log"))

    # ---- Chrome with one clip as its camera
    async def open(self, clip, w=844, h=390):
        await self.close()
        self.profile = tempfile.mkdtemp(prefix="chrome_", dir=self.a.clips)
        self.chrome = subprocess.Popen([self.chrome_bin, "--headless=new", "--no-sandbox", "--disable-gpu", "--ignore-certificate-errors", "--use-fake-device-for-media-stream",
            "--use-fake-ui-for-media-stream", f"--use-file-for-fake-video-capture={clip}", "--autoplay-policy=no-user-gesture-required", f"--remote-debugging-port={self.a.port}",
            "--window-size=900,900", "--user-data-dir=" + self.profile, "about:blank"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        def ready():
            try: urllib.request.urlopen(f"http://127.0.0.1:{self.a.port}/json", timeout=1); return True
            except Exception: return False
        for _ in range(150):                # a first start after a reboot can take half a minute; never block the event loop while waiting
            if await asyncio.to_thread(ready): break
            await asyncio.sleep(0.2)
        else: raise RuntimeError("Chrome did not start")
        from websockets.asyncio.client import connect
        t = json.load(await asyncio.to_thread(urllib.request.urlopen, urllib.request.Request(f"http://127.0.0.1:{self.a.port}/json/new?about:blank", method="PUT")))
        tab = self.tab = Tab(await connect(t["webSocketDebuggerUrl"], max_size=None, ping_interval=None, open_timeout=30))
        await tab.call("Runtime.enable"); await tab.call("Page.enable"); await tab.size(w, h)
        await tab.call("Emulation.setUserAgentOverride", userAgent=UA); await tab.call("Emulation.setTouchEmulationEnabled", enabled=True, maxTouchPoints=5)
        await tab.call("Page.navigate", url=f"{self.sec}/phone.html#settings"); await tab.call("Page.bringToFront")
        if await tab.until("!!window.__phone && window.__phone.connected === true && isSecureContext", 15) is not True: raise RuntimeError("phone app did not connect to Studio")
        await asyncio.sleep(0.5)
        if await tab.ev("!!document.querySelector('.connect') && !document.querySelector('.connect').hidden"): await tab.tap(".connect .btn.primary"); await asyncio.sleep(0.5)
        return tab
    async def camera_on(self):
        """Settings -> sensors on (a real tap) -> Autopilot -> Camera"""
        tab = self.tab
        if await tab.ev("location.hash") != "#settings": await tab.tap(".tab[data-tab=settings]")
        await tab.tap(".switch[aria-label='Phone sensors']")
        ok = await tab.until("window.__phone.sensors.status.camera === 'on' && !!window.__phone.sensors.video && window.__phone.sensors.video.videoWidth > 0", 12)
        if ok is not True: raise RuntimeError("camera did not come on: " + str(await tab.ev("JSON.stringify(window.__phone.sensors.status)")))
        await tab.tap(".tab[data-tab=autopilot]")
        if await tab.until("!!document.querySelector('.ap-root') && !!%s" % AP, 10) is not True: raise RuntimeError("Autopilot screen did not open")
        await tab.until(f"{AP}.info.link === 'sim'", 8)
        await tab.tap(".ap-seg button", "Camera")
        await tab.until(f"{AP}.info.source === 'camera' && {AP}.info.noSource === false", 5)
        await tab.ev(RECORDER)
    async def close(self):
        if self.tab:
            try: await self.tab.ws.close()
            except Exception: pass
            self.tab = None
        if self.chrome:
            self.chrome.terminate()
            try: self.chrome.wait(5)
            except Exception: self.chrome.kill()
            self.chrome = None; shutil.rmtree(self.profile, ignore_errors=True)

    def clip(self, sid):
        path = os.path.join(self.a.clips, sid + ".mjpeg")
        if not os.path.exists(path): n, size = make_clip(sid, path); print(f"  made {path} ({n} pictures, {size / 1e6:.1f} MB)")
        return path

    # ---- one clip
    async def scenario(self, s):
        tab, api, sid = self.tab, self.api, s["id"]
        print(f"\n== {sid}: {s['title']}", flush=True)
        if not await api.stand(): self.add(sid, s["family"], "virtual robot stands up", False, str(api.st("state_name"))); return
        path = await asyncio.to_thread(self.clip, sid)
        tab = await self.open(path); await self.camera_on()
        n = round(s["seconds"] * FPS)
        # wait for the clip to start over, then: learn the floor, (tap), go
        await tab.until("window.__stamp() >= %d" % (n - 8), s["seconds"] + 3, 0.03)
        await tab.until("window.__stamp() <= 2", 3, 0.015)
        x0, y0 = api.st("x_mm") or 0, api.st("y_mm") or 0; api.states.clear(); api.navs.clear()
        await tab.ev(f"window.__rows.length = 0; {CLICK}('Learn the floor again')")
        if s.get("tap"):
            await tab.until("window.__stamp() >= 8", 3, 0.015)
            r = json.loads(await tab.ev("JSON.stringify((() => { const r = document.querySelector('.ap-pic').getBoundingClientRect(); return [r.left, r.top, r.width, r.height]; })())"))
            await tab.touch(r[0] + r[2] * s["tap"]["x"], r[1] + r[3] * s["tap"]["y"])
        await tab.until("window.__stamp() >= 11", 3, 0.015)
        await tab.ev(f"{CLICK}('{'Follow' if s['mode'] == 'follow' else 'Explore'}')")
        mid = None
        t_end = time.monotonic() + s["seconds"] - 1.0
        while time.monotonic() < t_end:
            await asyncio.sleep(0.25)
            if self.a.shots and mid is None and time.monotonic() > t_end - s["seconds"] * 0.45:
                mid = os.path.join(self.a.shots, f"{sid}.png"); await tab.shot(mid)
        rows = json.loads(await tab.ev("JSON.stringify(window.__rows)"))
        info = json.loads(await tab.ev(INFO))
        await tab.ev(f"{CLICK}('Stop')")
        # clip time of every row: from the frame stamp while it moves, from the page clock while the picture is frozen
        out, anchor, prev = [], None, None
        for r in rows:
            if prev is None or r["frame"] != prev: anchor = (r["frame"] / FPS, r["now"])
            if prev is not None and r["frame"] < prev - n / 2: break            # the clip started over
            prev = r["frame"]; r["t"] = round(anchor[0] + (r["now"] - anchor[1]) / 1000, 3); out.append(r)
        rec = os.path.join(self.a.clips, sid + ".rows.json"); json.dump(out, open(rec, "w"))
        res = json.loads(node("eval", sid, rec))
        for c in res["checks"]: self.add(sid, s["family"], c["name"], c["ok"], c["detail"])
        # what Studio saw of it
        moved = ((api.st("x_mm") - x0) ** 2 + (api.st("y_mm") - y0) ** 2) ** 0.5 if api.st("x_mm") is not None else 0
        states = {x[1] for x in api.states}; nav = api.navs[-1] if api.navs else {}
        if s["kind"] == "open":
            self.add(sid, s["family"], "the drive reaches the virtual robot: it rolls and stays standing", moved > 300 and states == {"balancing"}, f"moved {moved:.0f} mm, states {sorted(states)}")
            self.add(sid, s["family"], "Studio is told what the phone does (nav)", nav.get("mode") == "explore" and len(api.navs) >= 5, f"{len(api.navs)} messages, last " + json.dumps({k: nav.get(k) for k in ("mode", "status", "free", "blocked")}))
        e = info["eye"]; self.timing[sid] = {"grabMs": e["grabMs"], "processMs": e["processMs"], "grabMaxMs": e["grabMaxMs"], "processMaxMs": e["processMaxMs"], "tickMs": info["timing"]["tickMs"],
            "tickMaxMs": info["timing"]["tickMaxMs"], "frames": e["frames"], "byFrames": e["byFrames"], "maxGapMs": e["maxGapMs"], "source": f"{e['sourceW']}x{e['sourceH']}", "rows": len(out)}
        if tab.logs: self.add(sid, s["family"], "no errors in the page", False, str(tab.logs[:2]))
        if not self.a.keep: os.remove(path)

    # ---- checks that are not clips
    async def extras(self):
        sid, fam = "extras", "browser"
        print("\n== extras: stopped camera, phone in hand, tap, upright phone, turned picture, words, timing", flush=True)
        api = self.api
        if not await api.stand(): self.add(sid, fam, "virtual robot stands up", False, str(api.st("state_name"))); return
        path = await asyncio.to_thread(self.clip, "indoor_open_planks")
        tab = await self.open(path); await self.camera_on()
        info = lambda: tab.ev(INFO)
        # words before anything runs
        await tab.until(f"{AP}.info.line === 'Ready'", 4); i = json.loads(await info())
        self.add(sid, fam, "camera mode, idle: says Ready and that the virtual robot moves by this camera", i["line"] == "Ready" and "virtual robot" in i["sub"] and i["camera"]["w"] == 640, f"{i['line']} / {i['sub']} / video {i['camera']}")
        # picture is not mirrored: the clip's door is on the left wall side
        px = json.loads(await tab.ev("JSON.stringify((() => { const c = document.querySelector('.ap-pic'), g = c.getContext('2d'); const d = (x, y) => Array.from(g.getImageData(x, y, 1, 1).data.slice(0, 3)); return { door: d(112, 80), wallRight: d(208, 80), floor: d(160, 200) }; })())"))
        self.add(sid, fam, "picture on screen is not mirrored (the door is left of the middle, as filmed)", px["door"][0] > px["door"][2] + 40 and abs(px["wallRight"][0] - px["wallRight"][2]) < 40, json.dumps(px))

        async def run_explore():
            await tab.ev(f"{CLICK}('Learn the floor again')"); await asyncio.sleep(0.6); await tab.ev(f"{CLICK}('Explore')")
            return await tab.until(f"{AP}.info.mode === 'explore' && {AP}.info.v > 0.1", 4)
        MEASURE = """(async (act) => { const ap = %s, v = window.__phone.sensors.video, tr = v.srcObject.getVideoTracks()[0]; const t0 = performance.now(); let stale = null, zero = null;
            ({ pause: () => v.pause(), disable: () => { tr.enabled = false; }, end: () => tr.stop() })[act]();
            while (performance.now() - t0 < 1500 && (stale === null || zero === null)) { await new Promise(r => setTimeout(r, 5)); const i = ap.info;
              if (stale === null && (i.stale || i.dark)) stale = performance.now() - t0; if (zero === null && i.v === 0 && i.w === 0) zero = performance.now() - t0; }
            await new Promise(r => setTimeout(r, 400)); const i = ap.info; return JSON.stringify({ stale, zero, line: i.line, note: i.note, mode: i.mode, status: i.status, reason: i.reason, isStale: i.stale, dark: i.dark }); })""" % AP
        # 1. the video is paused while exploring
        ok = await run_explore()
        m = json.loads(await tab.ev(MEASURE + "('pause')"))
        self.add(sid, fam, "video paused: stale and drive zero within 300 ms, says the picture stopped", ok is True and m["stale"] is not None and m["stale"] <= 300 and m["zero"] is not None and m["zero"] <= 300 and m["line"] == "I can't see: the picture stopped",
                 f"stale after {m['stale'] and round(m['stale'])} ms, drive zero after {m['zero'] and round(m['zero'])} ms, '{m['line']}', over the picture '{m['note']}', mode {m['mode']}")
        await tab.ev("window.__phone.sensors.video.play().then(() => true)")
        back = await tab.until(f"{AP}.info.stale === false && {AP}.info.v > 0.05", 4)
        self.add(sid, fam, "video plays again: carries on by itself", back is True, json.dumps({k: json.loads(await info())[k] for k in ("mode", "status", "v")}))
        # 2. the track is switched off (browsers send black frames then)
        m = json.loads(await tab.ev(MEASURE + "('disable')"))
        self.add(sid, fam, "camera track switched off: drive zero, says it can't see", m["zero"] is not None and m["zero"] <= 400 and m["line"].startswith("I can't see"), f"flagged after {m['stale'] and round(m['stale'])} ms ({'dark' if m['dark'] else 'stale'}), drive zero after {m['zero'] and round(m['zero'])} ms, '{m['line']}'")
        await tab.ev("window.__phone.sensors.video.srcObject.getVideoTracks()[0].enabled = true")
        await tab.until(f"{AP}.info.stale === false && {AP}.info.dark === false && {AP}.info.v > 0.05", 5)
        # 3. phone in hand (virtual robot + camera): tipping pauses, a knock is ignored
        MOTION = """((gx, gy, gz, knock) => { window.__mo && clearInterval(window.__mo); window.__mo = setInterval(() => dispatchEvent(new DeviceMotionEvent('devicemotion', {
            accelerationIncludingGravity: { x: gx, y: gy, z: gz }, acceleration: { x: knock, y: 0, z: 0 }, rotationRate: { alpha: 0, beta: 0, gamma: 0 }, interval: 16 })), 16); return true; })"""
        await tab.ev(MOTION + "(9.81, 0, 0, 0)"); await asyncio.sleep(0.5)
        await tab.ev(f"{CLICK}('Stop'); {CLICK}('Explore')"); await tab.until(f"{AP}.info.v > 0.1", 4)
        await tab.ev(MOTION + "(9.81, 0, 0, 25)"); await asyncio.sleep(0.8); i = json.loads(await info())
        self.add(sid, fam, "virtual robot + camera: a knock on the phone does not stop it", i["mode"] == "explore" and i["v"] > 0.05, f"{i['status']} v {i['v']}")
        await tab.ev(MOTION + "(6.3, 0, 7.5, 0)"); paused = await tab.until(f"{AP}.info.reason === 'phone_tilt' && {AP}.info.v === 0", 4); i = json.loads(await info())
        self.add(sid, fam, "virtual robot + camera: phone tipped 50 degrees pauses the drive and says so, without ending Explore", paused is True and i["mode"] == "explore" and i["halted"] is None, f"'{i['line']}' mode {i['mode']}")
        await tab.ev(MOTION + "(9.81, 0, 0, 0)"); back = await tab.until(f"{AP}.info.v > 0.05", 5)
        self.add(sid, fam, "phone held as before: carries on", back is True, json.loads(await info())["status"])
        await tab.ev("clearInterval(window.__mo)")
        # 4. timing with the processor slowed four times (a phone is not slower than that)
        await tab.call("Emulation.setCPUThrottlingRate", rate=4); await asyncio.sleep(4); i = json.loads(await info())
        self.timing["extras (CPU slowed 4x)"] = {"grabMs": i["eye"]["grabMs"], "processMs": i["eye"]["processMs"], "tickMs": i["timing"]["tickMs"], "grabMaxMs": i["eye"]["grabMaxMs"], "processMaxMs": i["eye"]["processMaxMs"], "tickMaxMs": i["timing"]["tickMaxMs"],
            "frames": i["eye"]["frames"], "byFrames": i["eye"]["byFrames"], "maxGapMs": i["eye"]["maxGapMs"], "source": "640x480", "rows": 0}
        await tab.call("Emulation.setCPUThrottlingRate", rate=1)
        # 5. the camera track ends for good
        m = json.loads(await tab.ev(MEASURE + "('end')"))
        self.add(sid, fam, "camera track ended: stale and drive zero within 300 ms", m["stale"] is not None and m["stale"] <= 300 and m["zero"] is not None and m["zero"] <= 300 and m["line"] == "I can't see: the picture stopped", f"stale after {m['stale'] and round(m['stale'])} ms, drive zero after {m['zero'] and round(m['zero'])} ms, '{m['line']}'")
        await tab.ev(f"{CLICK}('Stop')"); await asyncio.sleep(0.3)
        # 6. words for a blocked camera (the permission state comes from the shell's sensors)
        i = json.loads(await tab.ev(f"(async () => {{ const s = window.__phone.sensors; s.disable(); await new Promise(r => setTimeout(r, 400)); const off = {AP}.info; s.status.camera = 'denied'; await new Promise(r => setTimeout(r, 300)); const den = {AP}.info; s.status.camera = 'off'; return JSON.stringify({{ off: [off.line, off.sub, off.note], denied: [den.line, den.sub, den.note] }}); }})()"))
        self.add(sid, fam, "camera off and camera blocked are said in plain words", i["off"][0] == "I can't see: the camera is off" and i["denied"][0] == "I can't see: the camera is blocked" and i["denied"][2] == "Camera is blocked", json.dumps(i))

        # 7. geometry with drawn test pictures (a canvas stream handed to the view): tap mapping, upright phone, turn
        CARD = """(async (w, h, quarter) => {
          // upright picture U (always 4:3 after the cut): red on the left, blue on the right, floor below, a green ball at (0.70, 0.62)
          const U = document.createElement('canvas'); U.width = 640; U.height = 480; const u = U.getContext('2d');
          const c = document.createElement('canvas'); c.width = w; c.height = h; const g = c.getContext('2d');
          const paint = () => { u.fillStyle = '#b4b4b4'; u.fillRect(0, 0, 640, 240); u.fillStyle = '#967f64'; u.fillRect(0, 240, 640, 240); u.fillStyle = '#d22'; u.fillRect(0, 40, 200, 120); u.fillStyle = '#22d'; u.fillRect(440, 40, 200, 120);
            u.fillStyle = '#1c1'; u.beginPath(); u.arc(0.70 * 640, 0.62 * 480, 26, 0, 7); u.fill();
            for (let k = 0; k < 400; k++) { u.fillStyle = `rgba(${Math.random() * 255 | 0},${Math.random() * 255 | 0},${Math.random() * 255 | 0},.25)`; u.fillRect(Math.random() * 640, 250 + Math.random() * 230, 2, 2); }
            g.save(); g.fillStyle = '#000'; g.fillRect(0, 0, w, h); g.translate(w / 2, h / 2); g.rotate(-quarter * Math.PI / 2);      // the frame a phone turned that way would send
            const k = Math.max((quarter & 1 ? h : w) / 640, (quarter & 1 ? w : h) / 480); g.scale(k, k); g.drawImage(U, -320, -240); g.restore(); };
          paint(); clearInterval(window.__card); window.__card = setInterval(paint, 50);
          const v = window.__testVideo || document.createElement('video'); v.muted = true; v.playsInline = true; v.srcObject = c.captureStream(20); await v.play(); window.__testVideo = v;
          const ap = %s; ap.useVideo(v); ap.perception.clearTarget(); ap.perception.relearnFloor();
          await new Promise(r => setTimeout(r, 700));
          const pic = document.querySelector('.ap-pic'), pg = pic.getContext('2d'), d = (x, y) => Array.from(pg.getImageData(x, y, 1, 1).data.slice(0, 3));
          // where the ball is in the 4:3 cut: an upright frame (taller than 4:3) keeps its middle band, so things sit lower and bigger there
          const r = pic.getBoundingClientRect();
          return JSON.stringify({ video: [v.videoWidth, v.videoHeight], left: d(40, 30), right: d(280, 30), rect: [r.left, r.top, r.width, r.height], cam: ap.info.camera });
        })""" % AP
        async def card(name, w, h, quarter, ball):
            r = json.loads(await tab.ev(CARD + f"({w}, {h}, {quarter})"))
            red, blue = r["left"], r["right"]
            up = red[0] > 150 and red[2] < 90 and blue[2] > 150 and blue[0] < 90
            self.add(sid, fam, f"{name}: picture upright, left stays left", up and r["video"] == [w, h], f"video {r['video']}, left pixel {red}, right pixel {blue}, turn {r['cam']['turn']}")
            x, y = r["rect"][0] + r["rect"][2] * ball[0], r["rect"][1] + r["rect"][3] * ball[1]
            await tab.touch(x, y); await asyncio.sleep(0.5); i = json.loads(await info())
            col = await tab.ev(f"JSON.stringify({AP}.perception.targetColor())"); t = i["target"] or {}
            want = ball[0] * 2 - 1
            self.add(sid, fam, f"{name}: a tap on the ball picks the ball", bool(t.get("seen")) and abs(t["x"] - want) < 0.06 and json.loads(col)[1] > 150 and json.loads(col)[0] < 90, f"tapped at {ball} of the picture, target x {t.get('x')} (ball at {want:.2f}), colour {col}, '{i['line']}'")
        await tab.ev("window.__phone.sensors.status.camera = 'on'")
        await card("camera on its side (640 x 480)", 640, 480, 0, (0.70, 0.62))
        await tab.size(390, 844); await asyncio.sleep(0.6)
        # upright: the 480 x 640 frame shows U scaled by 4/3 around its middle; the view keeps the middle 480 x 360 band of it
        bx, by = 240 + (0.70 * 640 - 320) * 4 / 3, 320 + (0.62 * 480 - 240) * 4 / 3
        await card("phone upright (480 x 640), screen upright", 480, 640, 0, (bx / 480, (by - 140) / 360))
        await tab.size(844, 390); await asyncio.sleep(0.6)
        await tab.ev("window.__phone.face.setRot(90)")
        await card("rotation-locked phone, Screen turn right, front camera (frame arrives on its side)", 480, 640, 1, (0.70, 0.62))
        await tab.ev("window.__phone.face.setRot(270)")
        await card("rotation-locked phone, Screen turn left, front camera", 480, 640, 3, (0.70, 0.62))
        await tab.ev(f"window.__phone.face.setRot(0); clearInterval(window.__card); {AP}.useVideo(null)")
        if tab.logs: self.add(sid, fam, "no errors in the page", False, str(tab.logs[:2]))

    async def screenshots(self):
        """the Autopilot screen in camera mode, on its side and upright, mid run"""
        if not self.a.shots: return
        print("\n== screenshots", flush=True)
        await self.api.stand()
        tab = await self.open(await asyncio.to_thread(self.clip, "indoor_centre_bin_tiles")); await self.camera_on()
        await tab.until("window.__stamp() <= 2", 12, 0.02)
        await tab.ev(f"{CLICK}('Learn the floor again')"); await asyncio.sleep(0.8); await tab.ev(f"{CLICK}('Explore')")
        await asyncio.sleep(3.0); p1 = os.path.join(self.a.shots, "camera_landscape_exploring.png"); await tab.shot(p1)
        await asyncio.sleep(2.8); p2 = os.path.join(self.a.shots, "camera_landscape_obstacle.png"); await tab.shot(p2)
        await tab.ev(f"{CLICK}('Stop')"); await tab.size(390, 844); await asyncio.sleep(0.5)
        await tab.until("window.__stamp() <= 2", 12, 0.02)
        await tab.ev(f"{CLICK}('Learn the floor again')"); await asyncio.sleep(0.8); await tab.ev(f"{CLICK}('Explore')")
        await asyncio.sleep(3.0); p3 = os.path.join(self.a.shots, "camera_portrait_exploring.png"); await tab.shot(p3)
        await asyncio.sleep(2.8); p4 = os.path.join(self.a.shots, "camera_portrait_obstacle.png"); await tab.shot(p4)
        await tab.ev(f"{CLICK}('Stop'); window.__phone.sensors.video.pause()"); await asyncio.sleep(0.6)
        p5 = os.path.join(self.a.shots, "camera_portrait_picture_stopped.png"); await tab.shot(p5)
        sc = json.loads(await tab.ev("JSON.stringify([document.documentElement.scrollWidth, innerWidth, document.documentElement.scrollHeight, innerHeight])"))
        self.add("screenshots", "browser", "camera mode fits the screen upright (no scrolling)", sc[0] <= sc[1] and sc[2] <= sc[3], str(sc))
        for p in (p1, p2, p3, p4, p5): print("  shot", p)
        if not self.a.keep: os.remove(self.clip("indoor_centre_bin_tiles"))

    async def main(self):
        a = self.a
        os.makedirs(a.clips, exist_ok=True)
        if a.shots: os.makedirs(a.shots, exist_ok=True)
        self.start_studio()
        self.api = await Api(f"ws://127.0.0.1:{a.ws}/ui").start(); await asyncio.sleep(1.0)
        if (self.api.last.get("link") or {}).get("target") != "sim": await self.api.send(type="connect", target="sim"); await asyncio.sleep(1.5)
        scenarios = [s for s in json.loads(node("list")) if (not a.only or any(o in s["id"] for o in a.only))]
        try:
            if not a.extras_only:
                for s in scenarios:
                    try: await self.scenario(s)
                    except Exception as e: self.add(s["id"], s["family"], "ran", False, f"{type(e).__name__}: {e}")
            if not a.only or a.extras_only:
                for part in (self.extras, self.screenshots):
                    try: await part()
                    except Exception as e: self.add(part.__name__, "browser", "ran", False, f"{type(e).__name__}: {e}")
        finally:
            await self.close()
            try: await self.api.send(type="arm", on=False); await asyncio.sleep(0.3)
            except Exception: pass
            if self.studio: self.studio.send_signal(signal.SIGINT); self.studio.wait(10)
        self.report()

    def report(self):
        R = self.results
        print("\n" + "=" * 118 + "\nSCENARIO".ljust(40) + "CHECK".ljust(62) + "RESULT\n" + "-" * 118)
        for r in R: print(r["scenario"][:39].ljust(40) + r["check"][:61].ljust(62) + ("info" if r["ok"] is None else "PASS" if r["ok"] else "FAIL"))
        if self.timing:
            print("\nms per frame (running means; max in brackets)".ljust(40) + "grab".rjust(14) + "process".rjust(14) + "whole step".rjust(16) + "   frames  gap max  video")
            for k, t in self.timing.items():
                print(k[:39].ljust(40) + f"{t['grabMs']:.2f} ({t['grabMaxMs']:.1f})".rjust(14) + f"{t['processMs']:.2f} ({t['processMaxMs']:.1f})".rjust(14) + f"{t['tickMs']:.2f} ({t['tickMaxMs']:.1f})".rjust(16) + f"   {t['frames']:5d}  {t['maxGapMs']:5d} ms  {t['source']}{'' if t['byFrames'] else ' (no frame callback)'}")
        bad = [r for r in R if r["ok"] is False]; info = [r for r in R if r["ok"] is None]
        print(f"\n{len([r for r in R if r['ok']])} passed, {len(bad)} failed, {len(info)} measured (known weaknesses, see the details above)")
        for r in bad: print(f"  FAILED {r['scenario']}: {r['check']}  [{r['detail']}]")
        json.dump({"results": R, "timing": self.timing}, open(os.path.join(self.a.clips, "camera_e2e_results.json"), "w"), indent=1)
        print("details:", os.path.join(self.a.clips, "camera_e2e_results.json"))
        self.code = 1 if bad else 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--only", action="append", help="only clips whose id contains this (may be given more than once)")
    ap.add_argument("--extras-only", action="store_true"); ap.add_argument("--keep", action="store_true", help="keep the video files")
    ap.add_argument("--clips", default=os.path.join(tempfile.gettempdir(), "perceptx_camera_clips"), help="scratch folder for clips, recordings and the test Studio's data")
    ap.add_argument("--shots", default="", help="folder for screenshots (none taken when empty)")
    ap.add_argument("--robot", default="flamy_dc")
    ap.add_argument("--http", type=int, default=38080); ap.add_argument("--ws", type=int, default=38765); ap.add_argument("--https", type=int, default=38443); ap.add_argument("--wss", type=int, default=38766)
    ap.add_argument("--sim-port", type=int, default=34211); ap.add_argument("--port", type=int, default=19280, help="Chrome remote debugging port")
    a = ap.parse_args()
    if {a.http, a.ws, a.https, a.wss} & {8080, 8765, 8443, 8766}: sys.exit("those are the ports of the owner's Studio: pick others")
    run = Run(a)
    try: asyncio.run(run.main())
    finally:
        if run.chrome: run.chrome.terminate()
        if run.studio and run.studio.poll() is None: run.studio.terminate()
    sys.exit(getattr(run, "code", 1))
