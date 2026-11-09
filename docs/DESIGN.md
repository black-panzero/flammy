# Perceptx design direction (shared by iPhone app and Studio)

## The brief
Imagine Apple shipped a home robot. The phone app is the product — calm, warm, physical,
confident. Studio (laptop) is the pro tool behind it — Logic Pro / Xcode Instruments energy: dense
where it must be, quiet everywhere else. Same family, different jobs.

## Character
- **Flamy is a character, not a device.** The face is the hero of the phone app. Every state change
  (listening, thinking, driving, low battery, fallen) is expressed through the face and motion first,
  text second.
- **Calm technology.** Information appears when it matters. No dashboards-of-everything on the phone.
- **Physical.** Controls feel like objects: springy joystick, press-and-hold e-stop, sheets with
  detents. Motion is spring-based and interruptible.

## Palette (tokens — both platforms use these names)
| token | light | dark | use |
|---|---|---|---|
| `bg` | #F4F2EE (warm paper) | #0C0C0D | app background |
| `surface` | #FFFFFF | #161618 | cards/tiles |
| `surface-2` | #ECE9E3 | #1F1F22 | inset wells, segmented controls |
| `line` | rgba(20,18,15,.08) | rgba(255,255,255,.08) | hairlines |
| `text` | #16140F | #F3F1EC | primary text |
| `text-2` | #6B665C | #9A968D | secondary |
| `ember` | #FF5B1F | #FF6A2B | brand accent: live, armed, Flamy's identity. Use sparingly. |
| `ember-soft` | #FFE6DA | #3A1E12 | accent backgrounds |
| `ok` | #2F9E6B | #3DBE83 | balancing / healthy |
| `warn` | #D9930D | #F2B23A | low battery, limited tracking |
| `danger` | #D93A2B | #FF5547 | e-stop, fallen, faults |
| `eye` | — | #FFF4E8 | Flamy's eyes (warm white on true black) |

**Banned:** default blue accents, blue/purple glows, gradient text, glassmorphism stacked on glass,
neon "cyber" grids, emoji as icons, uppercase letter-spaced micro-labels everywhere, pulsing dots
for decoration, "AI ✨" badges, drop-shadow soup.

## Type
- iOS: SF Pro (system), SF Pro Rounded for Flamy's speech bubbles / big numerals, SF Mono for telemetry.
- Web: `-apple-system, "SF Pro Text", "Inter", system-ui` · numbers `ui-monospace, "SF Mono", "JetBrains Mono"` with `font-variant-numeric: tabular-nums`.
- Scale (px): 12 · 13 · 15 · 17 · 22 · 28 · 34 · 48. Weights 400/500/600 only.

## Shape & space
- 4-pt grid. Radii: 10 (controls) · 16 (cards) · 24 (sheets/tiles) · continuous corners on iOS.
- Shadows: one soft elevation only (`0 1px 2px rgba(0,0,0,.04), 0 8px 24px rgba(0,0,0,.06)` light; none in dark — use surface steps).
- Icons: SF Symbols on iOS; on web inline SVG drawn at 1.5px stroke, rounded caps, 20px grid (Lucide-like, hand-placed, no icon font).

## Motion
- Springs: response 0.35–0.5 s, damping 0.8–0.9. Nothing linear except progress.
- The face blinks every 3–6 s (randomized), eyes track the nearest person, ease into emotes over ~250 ms.
- Respect Reduce Motion: cross-fades instead of travel.

## iPhone app — information architecture
1. **Face** (default, full-screen, landscape-capable when docked): Flamy's eyes on black. Tiny status
   glyphs at the edge (link, battery). Tap → controls rise as a sheet. Long-press anywhere → hold-to-stop.
2. **Drive** sheet: big joystick, speed dial (Gentle / Normal / Lively), arm switch, hold-to-e-stop.
3. **Talk**: push-to-talk or "Hey Flamy"; transcript as speech bubbles; mission cards ("Checking the
   front door… → Open, 92% · photo").
4. **Places**: save the current spot ("Front door"), list with thumbnails.
5. **Robot**: pairing (BLE scan → Flamy-XXXX), Wi-Fi provisioning, battery, firmware info, tuning
   (advanced, behind a disclosure), Studio link, API key.

## Studio (laptop) — information architecture
Left rail (icons + labels): **Live** · **Tune** · **Missions** · **Simulate & Train** · **Builder** · **Logs**.
- **Live:** phone camera feed (large, when phone attached) or pose view; attitude instrument (pitch
  horizon), wheel speeds, battery, state chip; drive pad (WASD/arrows/gamepad); e-stop always
  top-right (`Space`).
- **Tune:** parameter groups with sliders + numeric fields, live strip charts (pitch, target pitch,
  wheel speed), push test, save to robot.
- **Missions:** type a task, watch steps, history with photo evidence.
- **Simulate & Train:** start MuJoCo sim robot, push it, run LQR synthesis / gain search, compare runs.
- **Builder:** robot manifests for every robot (Flamy, Rover, Crab: CAD render, BOM, joints, params; firmware status stated honestly, e.g. "planned"), hardware
  config, pin map per board, firmware flashing steps.
- **Logs:** filterable stream, recordings.
