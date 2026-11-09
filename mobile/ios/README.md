# Flamy for iPhone

The Flamy app is the robot's face and its brain. Docked on top of the two-wheeled balancer, the
iPhone sees (ARKit + Vision), listens and speaks (Speech, AVSpeechSynthesizer), decides (on-device
intent grammar, with Claude for open-ended requests and photo checks), and drives the ESP32 over
Bluetooth using FWP1 (`protocol/PROTOCOL.md`). Perceptx Studio on a laptop is optional.

## Requirements

- Xcode 16 or later (Swift 6 language mode; also builds with Xcode 26)
- iOS 17 or later
- Built and tuned for **iPhone 13** (A15, no LiDAR). Any iPhone with ARKit world tracking works;
  user-face tracking (eyes that follow you while you stand in front of the screen) needs a TrueDepth camera.
- No third-party packages.

## Build

```sh
brew install xcodegen
cd mobile/ios
xcodegen            # generates Flamy.xcodeproj from project.yml
open Flamy.xcodeproj
```

`project.yml` is the source of truth; regenerate after adding files. The test target bundles
`../../protocol/test_vectors.json` directly, so keep the repo layout intact.

### Signing

Select the **Flamy** target ▸ Signing & Capabilities ▸ pick your Team (or set `DEVELOPMENT_TEAM`
in `project.yml`). The bundle id is `ai.perceptx.flamy`; change it if it is taken on your account.
No special entitlements are needed. The Bluetooth background mode is declared in Info.plist.

### Tests

`⌘U` runs `FlamyTests/FWP1Tests.swift` (Swift Testing). It checks every vector in
`protocol/test_vectors.json`: frame encoding byte-for-byte, decoding (including from `Data`
slices), typed round-trips, rebuilding each payload from the reference's decoded fields, CRC check
value, COBS, and corrupted / oversize frames.

## First run

1. Three onboarding screens, told by the face: hello, permissions (camera, microphone, speech),
   then pairing.
2. **Pair my Flamy** scans for the FWP1 service and lists `Flamy-XXXX` robots by signal. Tap yours
   and Flamy greets you. The robot is remembered and reconnects by itself.
3. **Try without a robot** starts the in-app simulated robot. It speaks real FWP1 bytes, so arming,
   driving, telemetry, tuning and missions all work.

Later, in the face:

- **Tap**: the control sheet rises (Drive · Talk · Places · Robot).
- **Double-tap**: Flamy listens for one request.
- **Press and hold anywhere for 0.6 s**: stop. Missions are cancelled and the wheels are told to
  stop, but Flamy keeps balancing.
- **Hold to e-stop** (Drive sheet) sends ESTOP. The motors switch off, so a balancing Flamy will tip
  over: catch it. Re-arm it to recover.

## Docking the phone

- Mount the iPhone vertically above the axle with the **face forward** (the default physical mount,
  `screen_forward:=true` in `robots/flamy/urdf/flamy.urdf.xacro`). The rear camera then looks
  backward along the robot's −x axis. If you mount it the other way, change Robot ▸ Senses ▸
  Phone mount to *Camera forward*.
- Face forward, a balancer drives equally well in both directions, so vision-guided skills (go to,
  check, follow me, and the obstacle stop) drive **camera-first**, in reverse, while the face peeks
  over its shoulder. The joystick always drives face-forward. Look at me and come here find you with
  the **front** camera (ARKit user-face tracking) while world tracking keeps using the rear camera.
- Arm Flamy while holding it upright: it goes *Hold me upright…* and then *Balancing*.
- The screen stays awake while the app is connected to a real robot.
- Landscape docking works too; the face and the camera geometry follow the interface orientation.

## Talking to Flamy

These work offline: "come here", "follow me", "look at me", "turn around", "stop", "dance",
"go to the kitchen", "check the front door", "is the front door open?", "remember this as the
front door", "stand up" / "sit down", "how's your battery". You can chain them with "and then".

Anything else goes to Claude when an API key is saved (Robot ▸ Claude; it is stored in the Keychain).
The default model is `claude-opus-5-5` and can be changed there. **Check <place>** drives to the
place, takes 3 photos, asks Claude *"Is the door open, closed or ajar?"*, comes back, says the answer
and adds a mission card with the photo, verdict and confidence. It approaches camera-first, and
turns its face back toward you before it reports.

## Studio (optional)

Robot ▸ Studio: enter the laptop's IP and switch it on. The app connects to
`ws://<laptop>:8765/phone` (protocol/STUDIO_API.md) and streams robot state, camera frames
(640 px JPEG at about 4 fps), ARKit pose, speech, emotes, missions and places. Studio can drive,
e-stop, arm, tune, start missions and make Flamy speak, all through the phone, which stays the owner.

To drive the **Studio sim robot** from the phone, choose Robot ▸ Connection ▸ *Studio sim* and enter
the laptop IP (UDP port 4211). `127.0.0.1` would be the phone itself, and the sim robot must listen
on the laptop's LAN interface (`0.0.0.0`), not only on localhost.

## Code map

```
Flamy/
  App/          FlamyApp, AppModel (composition root, Studio command routing), RootView
  Link/         FWP1 codec + messages, param table, RobotState, RobotLink (20 Hz loop),
                BLE / UDP / simulated transports, StudioLink (WebSocket)
  Perception/   CameraDriver (single ARSession → Vision on capturedImage), Perception model
  Brain/        Arbiter, Localization (VIO + odometry), Places, Intent + IntentParser,
                Planner, ClaudeClient, Skills, SkillContext, MissionRunner, FaceModel, Brain
  Voice/        SpeechListener (push-to-talk, "Hey Flamy"), FlamyVoice, WakePhrase
  UI/Face       FaceView, FaceCanvas (Canvas + TimelineView), FaceAnimator, EyePose
  UI/Drive      DriveView, Joystick
  UI/Talk       TalkView, MissionCard
  UI/Places     PlacesView
  UI/Robot      RobotView, PairingView, TuningSection
  UI/Onboarding OnboardingView
  UI/Components Theme (tokens), ControlSheet, HoldButton
  Resources/    Colors.xcassets (DESIGN.md tokens, light + dark)
  Support/      Settings, Keychain, Haptics, Log/JSON, Geometry, WeakRef
FlamyTests/     FWP1Tests (all protocol vectors)
```

Safety lives in layers. The firmware enforces ownership, DRIVE TTL, command timeout and the fall
cut-off. The app sends DRIVE only while something wants motion, each with a 300 ms TTL, sends
HEARTBEAT at 5 Hz and ESTOP immediately (repeated twice). The Arbiter ranks safety reflexes above
manual drive, manual drive above skills, and skills above idle behaviour. Safety can only ever
reduce motion.

## Android plan

Android will be a second client of the same contracts and add no new protocol:

- FWP1 in Kotlin, validated against the same `protocol/test_vectors.json` in a JVM unit test.
- BLE through `BluetoothLeScanner` / `BluetoothGatt` with the same Nordic-UART-style UUIDs,
  `requestMtu(247)` (Android can ask, unlike iOS) and write-without-response on RX.
- Same 20 Hz DRIVE / 5 Hz HEARTBEAT loop, Arbiter priorities, skills and mission runner (a straight
  port of `Brain/`).
- ARCore for VIO and anchors, ML Kit or MediaPipe for person and face boxes, `SpeechRecognizer`
  and `TextToSpeech` for voice, the same Claude HTTP calls, and the Studio `/phone` WebSocket.
- Jetpack Compose UI with the same DESIGN.md tokens. The face renderer ports directly to `Canvas`.
