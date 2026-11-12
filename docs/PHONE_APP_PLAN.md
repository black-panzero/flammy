# The phone app: plan

Written 2026-11-12. Two products, one server.

| | Who | What it is for |
|---|---|---|
| **Studio** (desktop, `studio/web/index.html`) | the builder / developer | CAD, firmware, tuning, simulation, training, logs. Admin of every robot. |
| **Phone app** (`studio/web/phone.html`, installed from Safari) | anyone | Set a robot up, drive it, give it a face, let it move around on its own. No simulation pages, no training, no tuning. |

The phone app is a web app (PWA) served by Studio. It is not the native iOS app in `mobile/ios` (that one
cannot be built here: no Mac). Everything below is what a web app on an iPhone can really do.

## 1. What is on the phone (and what is not)

On the phone:

1. **Connect**: find Studio on the same Wi-Fi (the laptop is the local server). Later: sign in and reach it
   over the internet with the same login (not built now).
2. **Robots**: the virtual robot that runs on the laptop, and "Add a robot" for real hardware (the ESP32):
   power it, put it on Wi-Fi, Studio finds it, pick it.
3. **Control**: a joystick, stand up / sit / stop, speed, the robot's moves. The phone is a remote control
   when it is not riding on the robot.
4. **Face**: expressions, styles, full-screen face mode for when the phone is docked on the robot.
5. **Autopilot**: the phone looks through its camera and moves the robot: explore, follow, stop.
6. **Settings**: sensors and their permissions, the secure-address setup, screen turn.

Not on the phone: simulation controls, training, tuning, firmware, CAD, logs, missions editor, parameter tables.

## 2. How it connects

```
phone app  ── wss ──  Studio on the laptop  ── UDP ──  virtual robot (MuJoCo, on the laptop)
                                           └─ UDP ──  real robot (ESP32 on Wi-Fi, port 4210)
```

- Today the laptop is always in the middle. The phone never talks to the ESP32 directly.
- Why: an iPhone web page has no Bluetooth (Safari has no Web Bluetooth), no UDP, and from a secure page it
  may not open a plain `ws://` to the ESP32. The sensors need the secure page, so the bridge is the laptop.
- Phone alone with the robot ("edge", no laptop) needs one of:
  - the native app (BLE to the ESP32, already specified in `protocol/PROTOCOL.md`), which needs a Mac to build; or
  - the ESP32 serving `wss://` with a certificate signed by Studio's own CA (the phone already trusts it) and
    the app cached offline on the phone. This is the web route. Not built yet; see phase 3.

## 3. Perception and navigation on the phone

The phone does the seeing and the deciding; the robot only receives `drive v, w`.

| Input | From | Used for |
|---|---|---|
| Camera (front camera faces forward when docked) | `getUserMedia` | free floor ahead, obstacles, something to follow |
| Accelerometer + gyroscope, 60 Hz | `devicemotion` | tilt, bumps, being picked up, turning rate |
| Attitude + compass | `deviceorientation` | heading to hold or turn to |
| Microphone level | Web Audio | loud sound reactions (speech commands later) |
| Location | Geolocation | outdoors only; coarse |
| Robot state | Studio (`state`) | speed, pitch, odometry, battery, fallen / stopped |

Processing runs on the phone in plain JavaScript (no cloud, no laptop compute):

- **Free space**: learn what the floor looks like from the strip just ahead, then find per column how far the
  floor continues. Output: free distance left / centre / right, and "blocked".
- **Motion**: frame-to-frame change and looming, to notice something coming closer.
- **Target**: follow a colour the user taps.
- **Safety layer** (always on, also in manual drive when the camera is on): stop when blocked, when the camera
  is dark or stale, when the robot tilts or is bumped, when the link drops. Speed is capped in autopilot.
- **Behaviours**: Explore (wander without hitting things), Follow (keep the target centred and at a distance),
  Stop.
- **Practice room**: with the virtual robot there is nothing real to see, so the app draws a first-person view
  of a small virtual room from the simulated robot's position and feeds that to the same perception code. The
  whole loop (see, decide, drive) is testable without hardware.

Limits to know:

- One camera gives no depth. Free-space from floor appearance is a heuristic: it is fooled by a floor that
  changes colour, strong shadows, glass and dark rooms.
- **No LiDAR**: the iPhone 13 has none (Pro models only), and no browser exposes LiDAR anyway. ARKit world
  tracking, depth and LiDAR are native-app only.
- A web page stops when the screen locks or the app is in the background. Autopilot runs only while the app
  is open and the screen is on.

## 4. What the iPhone gives us

| Feature | In the web app | Notes |
|---|---|---|
| Screen | yes | the face, the controls |
| Touch | yes | joystick, buttons, tap to follow |
| Front and rear camera | yes (https, permission) | one camera at a time |
| Microphone | yes (https, permission) | level now; speech-to-text is unreliable in installed web apps |
| Speaker / voice | yes | `speechSynthesis` (the robot talks) |
| Accelerometer, gyroscope | yes (https, permission, a tap each launch) | 60 Hz |
| Attitude, compass | yes (same permission) | compass needs a figure-8 calibration now and then |
| Location (GPS) | yes (https, permission) | outdoors |
| Keep screen on | yes (https) | Wake Lock |
| Wi-Fi to Studio | yes | the only link today |
| On-device compute | yes | JavaScript / WebAssembly / WebGL on the A15 |
| Battery level, thermal state | no | not given to web pages on iOS |
| Vibration / haptics | no | not on iOS Safari |
| Bluetooth to the ESP32 | no | native app only |
| LiDAR / depth / ARKit pose | no | native app only; and no LiDAR on iPhone 13 at all |
| Ambient light, barometer, UWB | no | native app only |
| Runs in the background | no | native app only |

## 5. Phases

1. **Now** (this work): phone app with Connect, Robots, Control, Face, Autopilot, Settings; Studio recognises
   the phone; the phone's sensors and camera reach Studio; perception + navigation on the phone, proven on the
   virtual robot in the practice room.
2. **Next**: real robot on Wi-Fi through the laptop (the flow is already in the app; needs the hardware and
   flashed firmware); tune the free-space thresholds on a real floor; speech commands.
3. **Later**: phone alone with the robot (ESP32 `wss` + offline app, or the native app); internet relay with
   accounts; a learned detector (people, objects) if the heuristics are not enough.

## 6. Contract between the three parts (for whoever works on them)

Phone app ⇄ Studio: the `/ui` WebSocket (secure: `wss`, port from `/api/config`).

- Phone → Studio, first message and whenever it changes:
  `client {role: "phone", name, standalone, secure, w, h, showing: "control" | "face" | "autopilot" | ..., want: [types]}`.
  Studio then sends that connection only the message types in `want`, with `state` at 10 Hz.
- Studio lists these connections in `phone {…, web: [{name, addr, role, standalone, secure, showing, sensors}]}`
  and the desktop top bar shows the phone as connected. The native-app field `connected` is unchanged
  (missions and `via_phone` routing still depend on the native app only).
- Phone → Studio: the normal UI commands (`drive`, `arm`, `mode`, `estop`, `stand`, `move`, `connect`, `sim`,
  `workspace`, `face`, `face_look`, `face_blink`, `face_react`), plus `sensors`, `frame` (with `detections`)
  and `nav {mode, status, reason, free: [l, c, r], blocked, target, v, w}` which Studio relays as `phone_nav`.
- Safety: when a phone connection that sent a non-zero `drive` in the last second drops (or goes silent for
  0.6 s after one), Studio stops the robot.
- The `/face` socket and `face.html` keep working.
- Studio lists every connection in `sessions {sessions, brain}` (device, browser, network, and a role Studio
  derives: brain / controller / face / viewer; `hello.session` is the connection's own id). The desktop top bar
  shows it as "Devices". See `protocol/STUDIO_API.md` "Sessions".
- Added to the contract: `discover` → `discovered {robots: [{addr, name, board, fw, robot}]}` (which robots answer
  on the Wi-Fi, about 1.5 s), and `say` reaches the phone app when `"say"` is in `want`.

Files: server and desktop in `studio/perceptx_studio/`, `studio/web/js/{model,components,views}`; phone app in
`studio/web/phone.html`, `studio/web/css/phone.css`, `studio/web/js/phone/`; perception and navigation in
`studio/web/js/phone/perception.js`, `navigation.js`, `practice_room.js`, `autopilot_view.js`
(`autopilotView(ctx) -> {el, destroy}`, `ctx = {send, on, getState, sensors, video}`).
