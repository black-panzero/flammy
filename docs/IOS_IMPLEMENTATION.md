# iOS implementation: how to run the robot brain on the iPhone

Written 2026-11-12. Scope: Flamy first (two-wheeled balancer, ESP32 + MPU-6050), iPhone 13 (A15, no LiDAR), no Mac, no paid Apple account yet.

## Recommendation

1. **Yes, the on-robot brain has to be native Swift.** Bluetooth to the ESP32, the Neural Engine, ARKit pose, 100 Hz IMU and reliable speech are not reachable from Safari. Finish the app in `mobile/ios`; do not wrap the web app in Capacitor, React Native or Flutter.
2. **Keep the web app** as the setup tool, remote control, viewer and desktop Studio. It is not the brain of a docked phone.
3. **Build without a Mac:** edit on Ubuntu, build an unsigned `.ipa` on a GitHub Actions macOS runner, sign and install from the Windows PC with a free Apple ID (Sideloadly, or SideStore for on-phone refresh). Cost: 0 USD. Pay the 99 USD/year only when 7-day re-signing becomes the bottleneck; that buys TestFlight over the air.
4. **Balance (decided):** the balance calculation stays on the ESP32 at 200 Hz from the robot's own IMU. The phone sends control only (speed, turn, lean, modes, parameters) at about 20 Hz. The ESP32 has ample headroom, also for a small learned policy later (section 7).
5. **Biggest risk:** the Swift app (7,261 lines, Swift 6 strict concurrency) has never been compiled. The first job is to make CI compile it.

Evidence tags used below: **[V]** verified today from the linked source, **[R]** read in this repo, **[J]** my engineering judgment, **[U]** from memory, not verified today.

## 1. What the three routes give on an iPhone 13

Current platform state: iOS 27 is the current major version and it supports the iPhone 13 [V] (https://appleinsider.com/articles/26/06/08/ios-27-keeps-iphone-11-and-newer-compatibility). Xcode 27 shipped in September 2026 [V] (https://dev.classmethod.jp/en/articles/ios-dev-weekly-changes-20260918/).

| Resource | PWA (Safari, installed) | Native Swift | Hybrid shell (WKWebView + plugins) |
|---|---|---|---|
| Camera | `getUserMedia`, one camera, no depth [R] | AVFoundation, ARKit, full control | native side must own it; web frames are copies |
| Depth | none | no LiDAR; see section 3 | same as native, via plugin |
| IMU | `devicemotion`, about 60 Hz, user gesture needed for permission [U][V partly] | CoreMotion, about 100 Hz [V] | plugin |
| Neural Engine | not reachable (no WebNN) [V] | Core ML [V] | plugin |
| GPU compute | WebGPU since Safari 26, still unstable [V] | Metal, Core ML | WebGPU in WKWebView on iOS 26+ [V] |
| Bluetooth to ESP32 | none [V] | CoreBluetooth | plugin |
| Screen always on | Wake Lock works in installed web apps since 18.4 [V] | `isIdleTimerDisabled` | native call |
| Background | stops on lock or app switch [R] | BLE keeps running; camera does not [U] | as native |
| Speech to text | not available in installed web apps [V, old source] | Speech framework, on device [U] | plugin |
| Speech out | `speechSynthesis` | AVSpeechSynthesizer | either |
| Install | Safari, Add to Home Screen, CA profile | signed `.ipa` | signed `.ipa` |
| Needs macOS to build | no | yes (CI) | yes (CI) |

### PWA facts

- **WebGPU:** enabled by default in Safari 26 on iOS 26 [V] (https://web.dev/blog/webgpu-supported-major-browsers). Reports of memory growth and crashes with ONNX Runtime Web on iOS 26 exist [V] (https://bugs.webkit.org/show_bug.cgi?id=303203). I found no report confirming this is fixed on iOS 27.
- **WebNN:** not in Safari, and WebKit has given no implementation signal [V] (https://web-platform-dx.github.io/web-features-explorer/features/webnn, https://groups.google.com/a/chromium.org/g/blink-dev/c/5CWKSChYo98). So a web page cannot use the Neural Engine.
- **WebAssembly SIMD and threads:** SIMD is available; threads need cross-origin isolation headers from Studio [U].
- **Web Bluetooth:** not in Safari; WebKit remains opposed [V] (https://lists.w3.org/Archives/Public/public-web-bluetooth/2024Sep/0002.html). Third-party browser apps (Bluefy, WebBLE) add it on top of WebKit [V] (https://apps.apple.com/app/id6761301368). Usable for a one-off experiment, not as a foundation: no home-screen install, and I have not tested them with Studio's own CA.
- **Wake Lock:** fixed for Home Screen web apps in Safari 18.4 [V] (https://developer.apple.com/documentation/safari-release-notes/safari-18_4-release-notes).
- **DeviceMotion:** permission needs a user gesture [V] (https://developer.mozilla.org/en-US/docs/Web/API/DeviceMotionEvent/requestPermission_static). The 60 Hz rate and "a tap each launch" are from `docs/PHONE_APP_PLAN.md` and memory, not re-verified.
- **Storage:** Home Screen web apps are exempt from Safari's 7-day script-storage cap and get the same quota as in the browser since Safari 17 [V] (https://webkit.org/blog/14403/updates-to-storage-policy/).
- **Speech recognition:** WebKit said the API is unavailable in Home Screen web apps [V] (https://bugs.webkit.org/show_bug.cgi?id=225298). The source is from 2021 to 2023; I found no confirmation of a change.
- **Network:** sensors need https, so the page cannot open plain `ws://` to the ESP32, and there is no UDP [R]. The laptop stays in the middle.

Conclusion [J]: the PWA can be a good remote and a camera-only autopilot through the laptop. It cannot be "everything on the phone", because the link to the robot and the fastest compute path are missing.

### Native facts

- **CoreMotion:** Apple documents the maximum rate as hardware dependent, "usually at least 100 Hz" [V] (https://developer.apple.com/documentation/coremotion/cmmotionmanager/devicemotionupdateinterval). The 800 Hz accelerometer / 200 Hz device-motion batched API was announced for Apple Watch [V] (https://wwdcnotes.com/notes/wwdc23/10179); a forum answer says third-party iPhone apps cannot exceed about 100 Hz [V, community answer] (https://developer.apple.com/forums/thread/813136).
- **ARKit on a non-LiDAR phone:** 6-DoF camera pose from visual-inertial odometry, plane detection and feature points [U]. People occlusion with estimated depth works on A12 and later [V] (https://developer.apple.com/documentation/arkit/arconfiguration/framesemantics-swift.struct/personsegmentationwithdepth). `sceneDepth` and mesh reconstruction need LiDAR [V, secondary source] (https://zenn.dev/shu223/articles/arkit-lidar-depth).
- **Background modes:** `bluetooth-central` is already declared in `project.yml` [R]. Background Modes is available to free accounts according to Expo's reading of Apple's capability table [V, secondary] (https://expo.dev/blog/apple-developer-program-explained-free-vs-paid). Camera capture and ARKit stop in the background [U], so perception needs the app in front. For a robot face that is the normal state.
- **Entitlements:** Bluetooth, camera, microphone, speech, motion and local network need only Info.plist usage strings, no paid capability [U]. The README says "No special entitlements are needed" [R].

### Hybrid, React Native, Flutter

- A WKWebView or Capacitor shell still needs a macOS build, so it removes none of the no-Mac pain [J].
- The heavy parts (camera to Core ML, ARKit, BLE timing) must be native anyway. Passing camera frames from web to native costs copies, so the web layer would keep only UI [J].
- The Swift app already has its own face renderer, link layer and brain [R]. A shell would add a second runtime without replacing any of it.
- React Native and Flutter add a toolchain and plugin dependencies for the same native modules. Their only argument is Android, and the README already plans a Kotlin port against the same protocol vectors [R]. Not recommended [J].
- One narrow use of web tech inside the native app is worth keeping open: see section 8.

## 2. On-device model runtimes

| Runtime | Uses Neural Engine | Fit here | Notes |
|---|---|---|---|
| Core ML | yes | **choose this** | first-party, no dependency, Vision integration. Convert with `coremltools` on Linux [U] |
| ONNX Runtime (Core ML EP) | partly | only if a model will not convert | adds a binary dependency; not verified today |
| LiteRT (TensorFlow Lite) | via delegate | no | useful mainly for sharing with Android; not verified today |
| ExecuTorch | via Core ML backend | no for now | Core ML and MLX backends exist; recent releases need iOS 17 [V] (https://docs.pytorch.org/executorch/stable/using-executorch-ios.html) |
| MLX | no (GPU) | no | aimed at LLMs and training on Apple silicon [U] |
| ONNX Runtime Web / WebGPU | no | PWA only | stability problems on iOS 26, above |
| MediaPipe Tasks (web) | no | PWA only | WASM + GPU; no iPhone numbers found |

### Latency on A15-class hardware

| Model | Task | Measured | Source |
|---|---|---|---|
| Depth Anything V2 Small F16 (49.8 MB) | monocular depth | 31.1 ms iPhone 12 Pro Max, 33.9 ms iPhone 15 Pro Max, 26.2 ms iPhone 16 Pro | [V] https://huggingface.co/apple/coreml-depth-anything-v2-small and https://developer.apple.com/machine-learning/models/ |
| DETR ResNet50 F16 (85.5 MB) | semantic segmentation | 51 ms iPhone 13 Pro Max (A15) | [V] https://developer.apple.com/machine-learning/models/ |
| FastViT T8 F16 (8.2 MB) | classification | 0.83 ms iPhone 13 Pro Max | [V] same |
| FastViT MA36 F16 (88 MB) | classification | 4.47 ms iPhone 13 Pro Max | [V] same |
| YOLO26n | detection | 3.8 ms single image, 11.3 ms per live camera frame, iPhone 17 Pro | [V] https://docs.ultralytics.com/integrations/coreml |

No source gave a nano detector timing on an A15. My estimate is 8 to 15 ms model time and 20 to 30 ms per camera frame [J]. Depth Anything V2 Small on the plain iPhone 13 should land near 30 to 35 ms, since A14 and A17 Pro both measure there [J].

A workable budget [J]: detector at 15 fps, depth at 5 to 10 fps, ARKit pose at camera rate. The Neural Engine is shared, so latencies add. A docked phone with the screen on will heat up and throttle; measure after 10 minutes, not after 10 seconds.

Licence note: Ultralytics YOLO weights are AGPL-3.0 [V] (https://huggingface.co/edwsimon/yolo11n-coreml). Fine for a private hobby build; it matters if the app is ever distributed. Vision's built-in person and face requests (already used in `CameraDriver.swift` [R]) carry no such issue.

## 3. Depth without LiDAR

| Source | What it is | Verdict |
|---|---|---|
| Monocular depth model | relative depth, about 30 ms | primary choice; scale it with ARKit pose or the known camera height [J] |
| ARKit planes and feature points | sparse metric geometry, floor plane | use for floor and scale [U] |
| Rear dual-wide stereo | disparity from wide + ultrawide; supported on iPhones [V] (https://developer.apple.com/forums/thread/756719) | relative accuracy only; users report poor quality on iPhone 13 [V, anecdotal] (https://developer.apple.com/forums/thread/728992); cannot run inside an ARKit session [U] |
| Front TrueDepth | real short-range depth; faces forward when the screen faces forward | worth a test as a close obstacle sensor; range and coexistence with ARKit not verified |

## 4. Building and installing without a Mac

### Options

| Route | Cost | Works with free Apple ID | Verdict |
|---|---|---|---|
| GitHub Actions macOS runner, unsigned `.ipa` | 0 USD within quota | yes (signing happens later) | **primary** |
| Codemagic | 500 free macOS M2 minutes/month on a personal account, then 0.095 USD/min [V] (https://docs.codemagic.io/billing/pricing/) | yes | backup when Actions minutes run out |
| xtool on Linux or WSL | 0 USD | yes, password login | fastest loop later; see below |
| Xcode Cloud | 25 compute hours/month included [V] (https://developer.apple.com/xcode-cloud/get-started/) | no, needs the paid program | after paying |
| Rented cloud Mac | hourly; price not verified | yes | only for one-off tasks; the phone cannot be plugged into it |
| TestFlight | needs the 99 USD/year program; builds last 90 days [V] (https://developer.apple.com/help/app-store-connect/test-a-beta-version/testflight-overview) | no | the over-the-air route after paying |
| EU alternative distribution | n/a | n/a | irrelevant here |

GitHub Actions cost: this repo is private [R, `gh repo view`], so macOS minutes count 10 times against the allowance and cost 0.062 USD/min beyond it [V] (https://docs.github.com/en/billing/reference/actions-runner-pricing). The Free plan's 2,000 minutes therefore give about 200 macOS minutes a month (plan allowance from a third-party page, not GitHub's own). At an estimated 5 to 8 minutes per build [J] that is 25 to 40 builds. Ways to stretch it: trigger only on changes under `mobile/ios`, cache derived data, or mirror `mobile/` and `protocol/` to a public repo where standard runners are free.

Runner Xcode: the `macos-26` image defaults to Xcode 26.6; an Xcode 27 image went to public preview in July 2026 [V] (https://github.blog/changelog/2026-07-16-xcode-27-runner-image-now-in-public-preview). The project targets iOS 17 and Xcode 16 or later [R], so Xcode 26 is enough.

### Free Apple ID limits

- Apps expire 7 days after signing, 3 apps per device, 10 App IDs per week [V] (https://docs.sidestore.io/docs/faq, https://expo.dev/blog/apple-developer-program-explained-free-vs-paid).
- Not available without the paid program: push, iCloud, Sign in with Apple, NFC, Apple Pay, associated domains [V, secondary] (Expo link above). None are used by this app.
- Apple's own capability matrix (https://developer.apple.com/help/account/reference/supported-capabilities-ios) did not render its check marks in my tool, so the per-capability list above rests on secondary sources.
- Developer Mode must be switched on in iOS settings before a sideloaded build opens [U].

### Install tools on Windows

| Tool | How | Notes |
|---|---|---|
| Sideloadly | USB, signs the `.ipa` with your Apple ID | simplest; re-sign every 7 days from the PC |
| SideStore via iloader | one USB install, then refreshes on the phone through LocalDevVPN [V] (https://github.com/nab138/iloader, https://docs.sidestore.io/docs/faq) | removes the weekly cable step; uses one of the 3 app slots |
| AltStore + AltServer | USB or same Wi-Fi | works, needs the PC running |

Both need Apple's device driver from iTunes on Windows [V] (iloader link). Community guides for SideStore on iOS 27 exist [V] (https://iphonewired.com/firmware-update/1164300/), but I found no official statement from SideStore, Sideloadly or AltStore on iOS 27. Check each tool's release notes before updating the phone to a new iOS version. Use a secondary Apple ID for signing.

### The recommended loop

1. Edit Swift on Ubuntu. Push to a branch.
2. GitHub Actions on `macos-26`: `brew install xcodegen`, `xcodegen` in `mobile/ios`, then
   `xcodebuild -scheme Flamy -configuration Release -sdk iphoneos -destination generic/platform=iOS CODE_SIGNING_ALLOWED=NO build`,
   copy `Flamy.app` into a `Payload/` folder, zip it as `Flamy.ipa`, upload as an artifact.
3. On Windows: download the artifact, drop it on Sideloadly (or open it in SideStore on the phone), install.
4. Read logs in the app's own log view and in Studio (section 4, last part).

Turnaround is about 10 to 15 minutes per iteration [J]. Run the `FlamyTests` target on a simulator in CI only on demand; it costs minutes.

Cheaper compile checks [J]: move the code with no Apple-framework imports (FWP1 codec, param table, intent parser, arbiter, planner) into a local Swift package and test it on a Linux runner in a `swift` container. Linux minutes are not multiplied.

### xtool

xtool builds a SwiftPM-based iOS app on Linux or WSL, signs it and installs it over USB [V] (https://github.com/xtool-org/xtool). Its current Linux guide asks for the Swift 6.4 toolchain, `usbmuxd`, and an Xcode 27.1 `.xip` from which it builds the SDK; free accounts log in with a password mode that uses private Apple APIs [V] (https://github.com/xtool-org/xtool/blob/main/Documentation/xtool.docc/Installation-Linux.md).

Limits for this owner: the Ubuntu laptop has 3 to 5 GB free and no Swift installed [R], which is not enough for the toolchain plus Xcode archive [J]. The project uses XcodeGen and an asset catalog; xtool wants a SwiftPM layout, and I did not verify its asset-catalog support. It is a single-maintainer project [V] (https://forums.swift.org/t/xtool-cross-platform-xcode-replacement-build-ios-apps-on-linux-and-more/79803). Treat it as a later upgrade on the Windows PC under WSL, once the app compiles in CI.

### What a paid account changes

- Signing lasts a year, no 3-app limit [V] (SideStore FAQ above).
- CI can sign and upload; the phone installs from TestFlight over the air. No Windows step.
- Xcode Cloud hours and xtool's API-key login become available [V] (links above).

### What cannot be done without a Mac

- Breakpoints and LLDB on the device, Instruments (time profiler, energy, Core ML performance reports), SwiftUI previews, the simulator on your desk, the view debugger [U].
- A rented cloud Mac does not fix device debugging, because the phone has to be attached or on the same network [J].

Substitutes [J]: stream logs over the existing `StudioLink` WebSocket [R] and keep an in-app log screen; add an in-app benchmark screen that reports model latency and thermal state; read the device console and crash reports on Ubuntu with `libimobiledevice` tools (`usbmuxd` is already installed [R]). If the native app becomes the main product, a used Apple-silicon Mac mini is the honest long-term answer.

## 5. Where the web app still earns its place

- **Setup and provisioning** from any device with a browser, including the CA profile and Wi-Fi.
- **Remote control and viewer** for a second phone, tablet or laptop while the docked phone is the brain.
- **Desktop Studio**: CAD, firmware, tuning, simulation, training, logs.
- **Practice room**: the full see, decide, drive loop against the virtual robot, with no hardware and no Apple toolchain [R].
- **Android and guests** until a Kotlin app exists.

One change to `docs/PHONE_APP_PLAN.md` phase 3 [J]: drop the "ESP32 serves `wss` with a Studio-signed certificate" route for phone-alone operation. TLS on the ESP32 next to BLE and the control loop is costly, and the native app already covers that case over BLE.

## 6. Sharing work between the two codebases

| Thing | Shared how |
|---|---|
| Robot protocol | `protocol/test_vectors.json` stays the contract; Swift tests already bundle it [R] |
| Studio link | one message schema; the native app uses `/phone`, the web app `/ui` [R]. Converge the `nav`, `sensors` and `frame` payload shapes |
| Face | share a rendering spec (expression parameters, timings, colour tokens from `DESIGN.md`), not code. `FaceCanvas.swift` and the web face both implement it |
| Navigation logic | keep `navigation.js` free of DOM and browser APIs: a pure step function from `{free: [l, c, r], blocked, target, state}` to `{v, w, status}` |
| Perception | not shared. Web uses the floor-appearance heuristic; native uses Core ML and ARKit and emits the same output shape |

Stopgap [J]: the native app can run the pure `navigation.js` in JavaScriptCore, fed by native perception. That gives one navigation behaviour on both platforms within days. Port to Swift once the behaviour settles, and keep the JS version as the reference with shared test cases (input and expected output as JSON, like the protocol vectors). A WKWebView is not needed for this.

## 7. Self-balancing: on the ESP32, commanded by the phone

**Decided (owner, 2026-11-12):** the balance calculation stays on the ESP32, from the robot's own IMU. The phone sends control only: speed, turn, lean and setpoints, modes, parameters. Vision and navigation run on the phone.

Why the full loop on the phone was ruled out: iOS grants BLE connection intervals of 15 ms or more, in 15 ms steps, and the app can neither read nor fix the value [V] (https://devzone.nordicsemi.com/f/nordic-q-a/106337/adhering-to-apple-accessory-design-guidelines-for-ble-connection-intervals, https://developer.apple.com/forums/thread/770717). That caps a phone loop at 33 to 66 Hz with 15 to 60 ms of delay and one extra interval per lost packet, against 200 Hz and about 5 ms on board. A call, a system alert or an app crash stops the phone loop outright, and the robot falls. The on-board controller would have to stay as the fallback anyway, so nothing is saved.

### 7.1 Can the ESP32 carry it

What runs today [R, `robots/flamy/firmware/src`]:

| Item | Value |
|---|---|
| Control task | 200 Hz, priority 20, own core on dual-core boards, paced by `vTaskDelayUntil` (`control.cpp`, `flamy_config.h`) |
| Comms task | other core, priority 5, polls every 1 ms, so input latency is 1 to 2 ms (`comms.cpp`) |
| IMU | MPU-6050 at 1 kHz with a 42 Hz low-pass; one 14-byte I2C read per cycle, about 0.4 ms (`imu_mpu6050.cpp`, `control.cpp` header) |
| Controller | complementary filter, PD on pitch, PI speed loop at 50 Hz, yaw feedforward and feedback (`protocol/PROTOCOL.md`) |
| Learned parts already on board | compiled policies for balance (gains), get-up, rest-down and turns (an 8-5-2 network); hidden width limit 64 (`lib/skills/src/skill_policy.h`, `skills_generated.h`) |
| Flamy 1 | `robots/flamy_dc/firmware` builds the same `src/` and `lib/` with the DC backend and its own defaults; same loop |

Headroom [J]: the period is 5,000 µs. The I2C read is about 400 µs and the filter, two loops and supervisor are a few hundred floating-point operations, so the cycle should use well under 1 ms on a 240 MHz ESP32 or ESP32-S3. This is an estimate: the firmware reports `loop_us`, which is the measured period, not the busy time. Add a busy-time field (time from wake to motor write, plus its maximum) before relying on it.

Cost of a learned balance policy or gain schedule, if wanted later [J]:

| Addition | Work per cycle | Estimated time at 200 Hz | Flash / RAM |
|---|---|---|---|
| Gain schedule (table over speed or battery, linear interpolation) | tens of operations | under 10 µs | under 1 kB |
| Residual network 14-16-8-2, ReLU | about 370 multiply-adds | 30 to 60 µs | 1.6 kB as float32 |
| Network 14-32-32-2, ReLU | about 1,500 multiply-adds | 0.1 to 0.2 ms | 6 kB |
| Network 14-64-64-2 (the current width limit) | about 5,100 multiply-adds | 0.4 to 0.8 ms | 20 kB |

- Even the largest fits in the 5 ms period several times over. `tanhf` is slow in software; use ReLU or a lookup table in hidden layers [J].
- ESP32 and ESP32-S3 have a hardware single-precision FPU. The ESP32-C3 and ESP32-S2 builds in `platformio.ini` do not [U]; keep learned policies off those or use fixed point.
- The classic ESP32 build is already tight on IRAM and app size (`fas_iram_trim.py`, `huge_app.csv`) [R]. The ESP32-S3 N16R8 has room to spare and is the board to standardise on [J].
- Any learned output should be a clamped residual on top of the PD law, so a bad policy degrades to the hand-tuned controller rather than to a fall [J].

Conclusion: the ESP32 supports the balance calculation, including a small learned policy, with a wide margin. Nothing about balance needs the phone's processor.

### 7.2 What the phone sends, and how fast

| Message | Rate today | Purpose | Notes |
|---|---|---|---|
| DRIVE `v, w, ttl` | 20 Hz while there is intent, TTL 300 ms [R, `RobotLink.swift`] | speed and turn | setpoint is ramped on board (`max_accel_mm_s2` 1500) |
| HEARTBEAT | 5 Hz, always [R] | owner liveness | also keeps UDP telemetry subscribed |
| ARM, MODE, STAND, SKILL | on events | modes, kickstand, get-up, turns | ACK returned |
| PARAM_SET | on change, a few Hz at most | gains, `pitch_trim_deg`, `max_tilt_deg`, limits, neck angles | robot replies with the clamped value |
| ESTOP | immediately, sent twice [R] | motors off | accepted from any source |

Is 20 Hz enough [J]: yes. The phone's commands feed the 50 Hz speed loop through a ramp, so they are slow setpoints by design. The delay that matters is from camera to wheel command:

| Stage | Typical | Source |
|---|---|---|
| Camera frame | 33 ms at 30 fps | |
| Detector or depth model | 20 to 35 ms | section 2 |
| Navigation step | under 1 ms | [J] |
| BLE write waits for the next connection event | 0 to 15 ms, or 0 to 30 ms at a 30 ms interval | calculated from the interval; firmware asks for 15 to 30 ms [R, `link_ble.cpp`] |
| ESP32 comms poll | 1 to 2 ms | [R] |
| Total | about 60 to 100 ms | |

At the 0.9 m/s speed limit that is 5 to 9 cm of travel before a stop command lands, and autopilot runs slower than the limit. The radio is a minor share. Raising DRIVE to 30 Hz matches a 30 ms interval; going faster buys nothing.

BLE or Wi-Fi for the docked phone [J]:

| | BLE | Wi-Fi UDP 4210 |
|---|---|---|
| Needs | nothing else | a router, or the ESP32 soft-AP (then the phone has no internet on Wi-Fi) |
| Added latency | 0 to 30 ms, bounded by the interval | a few ms typical, occasional long gaps; not measured here |
| Loss handling | link-layer retransmit, one interval per retry | none; the next DRIVE replaces the lost one |
| Background | allowed with `bluetooth-central` | stops with the app |
| Use for | phone to robot | Studio to robot, and the phone only when BLE is absent (ESP32-S2) |

Modem sleep is already off on the ESP32 Wi-Fi link to avoid 100 ms spikes [R, `link_udp.cpp`]. BLE and Wi-Fi share one radio on the ESP32, so running both adds some jitter [U].

Lean and setpoints: DRIVE carries speed and turn only. A standing lean or balance-point offset goes through PARAM_SET `pitch_trim_deg` (id 8) and `max_tilt_deg` (id 9) today [R]. If the phone needs to command lean continuously (expressive nods, bracing before a bump), add an optional `i16 lean_cdeg` field to DRIVE in the same backward-compatible way STAND got its optional byte, rather than streaming PARAM_SET [J].

What the robot does when commands stop [R, `protocol/PROTOCOL.md`, `lib/safety`]:

| Event | Robot response |
|---|---|
| No new DRIVE within its TTL (300 ms from the app, 1000 ms maximum) | setpoint ramps to zero; it keeps balancing in place |
| No frame of any kind from the owner for `cmd_timeout_ms` (default 500) | fault CMD_TIMEOUT, setpoint zero, still balancing |
| App paused, crashed or phone out of range | same two rules; another client can then CLAIM |
| Pitch beyond `fall_angle_deg` | kickstand catch, then RESTING; without a stand, motors off and FALLEN |
| ESTOP from anyone | motors off, stand deployed, latched until ARM |

So a frozen phone costs at most 300 ms of continued motion at the last command, then a standing robot. For autopilot, shorten the DRIVE TTL to 150 to 200 ms so a stalled app stops the robot sooner [J].

### 7.3 Getting tuned parameters or a trained policy onto the ESP32

| Path | Carries | From | Exists | Use for |
|---|---|---|---|---|
| PARAM_SET, then PARAM_SAVE to NVS | the 37 parameters: balance gains, trims, limits | phone (BLE) or Studio (UDP) | yes [R] | all tuning; `TuningSection.swift` and Studio already do it |
| Skill package, kind `gains` | a gain set per skill | Studio training (`robots/flamy/training/skillpack.py`) | yes, compiled in [R] | promoted gain sets |
| Skill package, kind `mlp` or `sequence`, compiled by `scripts/gen_skills.py` and flashed over USB | network weights as `const` arrays | laptop | yes [R] | trained policies today |
| Firmware update over Wi-Fi from Studio | whole firmware, policies included | laptop | no | removes the USB cable; needs an OTA partition table (not the `huge_app.csv` used on the 4 MB board [U]) |
| Policy upload at run time (`POLICY_SET`) | one small network or schedule table | phone or Studio | no | only if policies must change without a reflash |

Recommended order [J]:

1. **Now:** parameters only. Train or tune in Studio or on the phone, write with PARAM_SET, keep with PARAM_SAVE. A gain schedule can start on the phone as a slow PARAM_SET of the gains when speed band or battery voltage changes; that tolerates any latency.
2. **Next:** move the schedule on board as a small table parameterised by a handful of new parameter ids, so it keeps working when the phone is silent.
3. **Later, if a learned balance policy is wanted:** train in Studio's simulator (the CMA-ES tooling exists), ship it as a compiled skill package over USB as today, and add over-the-air firmware update on the S3 board.
4. **Only if needed:** `POLICY_SET`. A design that fits the protocol: frames of `u8 slot, u16 offset, u16 total, bytes`, a final frame with a CRC-32 and the layer shape, storage in an NVS blob, accepted only while IDLE or RESTING, activated by a parameter, with the output clamp fixed in firmware. A 14-16-8-2 network is 1.6 kB, seven frames; a 14-32-32-2 network is 6 kB, about 27 frames, a second or two over BLE.

Not recommended: flashing firmware over BLE from the phone. A 1 MB image at BLE throughput takes minutes and the gain over Wi-Fi from Studio is nil [J].

The phone's role in balance, then, is supervisory: choose speed, turn and lean; switch modes and skills; watch STATE, IMU and ACTUATORS telemetry for faults and drift; and write parameters. Its own IMU is a useful cross-check for `pitch_trim_deg` and for detecting a bad robot IMU, at any rate it likes, because nothing fast depends on it.

### 7.4 Checks worth doing

1. Add the busy-time measurement to the control task and confirm the headroom figure on both boards.
2. Log the negotiated BLE connection interval on connect and on each parameter update (`link_ble.cpp`), and connect once with a generic BLE app (the service uses Nordic-UART UUIDs [R]) to see what the iPhone grants. This tells you the real command latency, with no Swift needed.
3. Once the app runs, have the ESP32 report DRIVE inter-arrival statistics in a LOG frame under perception load, and pick the DRIVE TTL from that.

## 8. Sessions: one brain, several viewers

The firmware already has the rule: one owner may send DRIVE, the phone has priority on CLAIM, and ESTOP from anyone always wins [R]. Build the session model on that.

| Role | Who | May do |
|---|---|---|
| Brain | the docked phone (native app), one per robot | owns the FWP1 link over BLE, runs perception and navigation, renders the face |
| Controller | another phone or the desktop | sends intents (drive, mission, speak) to the brain, never DRIVE to the robot while a brain is present |
| Viewer | any browser | state, video thumbnails, face mirror; ESTOP only |

- With a laptop present, Studio is the hub: the brain connects on `/phone`, everyone else on `/ui` [R].
- Without a laptop, the brain can later host a small WebSocket and page itself for viewers on the same Wi-Fi [J]. Not needed now.
- When the brain disconnects, Studio may claim ownership as it does today [R].

## 9. Roadmap

| Phase | Result |
|---|---|
| 0, this week | app compiles in CI, installs on the phone, BLE interval measured |
| 1 | native app drives the real robot over BLE: face, joystick, state, Studio link, in-app logs |
| 2 | Core ML detector and depth, ARKit pose, shared navigation step function, benchmark screen |
| 3 | phone as balance supervisor: speed, turn and lean commands, mode and skill selection, parameter writes, fault watching; on-board gain schedule if wanted |
| 4 | paid account and TestFlight if the weekly re-sign hurts; viewer hosting on the phone; Android |

The web app continues on its own plan in parallel (phases 1 and 2 of `docs/PHONE_APP_PLAN.md`).

### First three steps this week

1. **Make it compile.** Add a workflow that runs the build command from section 4 on `macos-26`, limited to changes under `mobile/ios`. Expect several rounds of Swift 6 concurrency errors; fix them from the CI log. Upload the unsigned `Flamy.ipa`.
2. **Get it on the phone.** On the Windows PC install iTunes and Sideloadly, create a secondary Apple ID, switch on Developer Mode on the iPhone, install the artifact, and run "Try without a robot" [R]. Then pair with the ESP32.
3. **Measure the robot side.** Add the control-task busy-time field and the BLE connection-interval log to the firmware (section 7.4, checks 1 and 2), and connect once from the iPhone with a generic BLE app. Both are possible before the Swift app works.

## 10. Not verified

- Sideloadly, AltStore and SideStore on iOS 27: only community guides, no official statement.
- Apple's free-tier capability matrix: read through secondary sources only.
- Apple's current Accessory Design Guidelines PDF: interval rules taken from Nordic and Silicon Labs summaries.
- DeviceMotion rate in Safari, and whether WebGPU and ONNX Runtime Web are stable on iOS 27.
- Speech recognition in installed web apps on iOS 26 and 27 (the source is from 2021 to 2023).
- Any detector latency on an A15; Depth Anything V2 Small on the plain iPhone 13.
- TrueDepth range and whether it can run next to ARKit world tracking.
- LiteRT and ONNX Runtime delegate status on iOS; MediaPipe web performance on iPhone.
- Wi-Fi UDP latency and jitter between this phone and this ESP32; BLE delays in section 7.2 are calculated from the interval.
- Control-task busy time on the ESP32 and all policy timing figures in section 7.1: estimates, since the firmware reports only the loop period.
- FPU absence on ESP32-C3 and ESP32-S2, and the partition layout needed for over-the-air updates: from memory.
- xtool disk needs and asset-catalog support; rented-Mac prices; whether the Xcode 27 runner image is generally available; the GitHub Free plan's minute allowance (third-party figure).
