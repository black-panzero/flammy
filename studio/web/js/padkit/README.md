# padkit

A self-contained gamepad module: it reads a controller through the browser Gamepad API, maps physical
controls to the actions *you* define, saves the mapping, and draws a game-style controls screen (the front
view of the pad with a labelled line to every button) where the mapping is changed.

It has no dependencies and imports nothing from the app around it. Copy the `padkit/` folder into another
project and it works there; in Perceptx Studio it drives the robots (`studio/web/js/gamepad.js` is the bridge).

```
padkit/
├── index.js          exports
├── engine.js         createPad(): polling, dead zone, bindings, swaps, capture, profiles (no DOM)
├── config_view.js    padConfig(): the controls screen
├── drag.js           pointer drag and drop (mouse, pen, touch)
├── padkit.css        styles (loaded by config_view.js; uses the host's tokens if it has them)
└── layouts/ds4.js    DualShock 4: controls, standard-mapping indices, drawing, label positions
```

## Use it

```js
import { createPad, padConfig, DS4 } from './padkit/index.js';

const pad = createPad({
  layout: DS4,
  profile: 'quad-1',                 // one saved mapping per profile key (localStorage, or pass `storage`)
  actions: [
    { id: 'throttle', kind: 'axis', group: 'Flight', label: 'Throttle', default: 'ly', invert: true, positive: 'up' },
    { id: 'yaw',      kind: 'axis', group: 'Flight', label: 'Yaw',      default: 'lx', positive: 'right' },
    { id: 'pitch',    kind: 'axis', group: 'Flight', label: 'Pitch',    default: 'ry', invert: true, positive: 'forward' },
    { id: 'roll',     kind: 'axis', group: 'Flight', label: 'Roll',     default: 'rx', positive: 'right' },
    { id: 'kill',     kind: 'button', group: 'Safety', label: 'Motor kill', default: 'circle', critical: true, down: () => link.kill() },
    { id: 'arm',      kind: 'button', group: 'Safety', label: 'Arm / disarm', default: 'options', down: () => link.toggleArm() },
    { id: 'land',     kind: 'button', group: 'Flight', label: 'Land', default: 'cross', down: () => link.land() },
  ],
});

setInterval(() => {
  pad.poll();                                    // fires button actions (down / up)
  link.sticks(pad.axis('throttle'), pad.axis('yaw'), pad.axis('pitch'), pad.axis('roll'));
}, 20);

const screen = padConfig(pad);                   // { el, show, hide, refresh, destroy }
document.querySelector('#controls').append(screen.el);
screen.show();                                   // starts its animation loop; hide() stops it
```

### Actions

| field | meaning |
|---|---|
| `id`, `label`, `group`, `hint` | identity and text in the list |
| `kind` | `button` (fires `down()` / `up()`) or `axis` (read with `pad.axis(id)`, −1…1; 0…1 on a trigger) |
| `default` | control id it starts on (`cross`, `l1`, `lx`, … see the layout) |
| `invert` | axis starts inverted (sticks report up as −1) |
| `positive` | axis: the word for +1, used when binding by pushing the stick ("push towards *forward*") |
| `available()` | false greys the action out and stops it firing (e.g. a robot without that feature) |
| `critical` | marks a safety action in the list |

Axis actions accept sticks and the analog triggers; button actions accept buttons and triggers. Each
control holds at most one action and each action at most one control: binding to a taken control swaps.

### Engine API

`poll()`, `axis(id)`, `held(id)`, `assign(action, control)`, `swapActions(a, b)`, `clear(id)`,
`setInvert(id, on)`, `setDeadzone(v)`, `reset()`, `useProfile(key)`, `setActions(list)`,
`capture(id, cb)` / `cancelCapture()`, `exportProfile()` / `importProfile(json)`,
`on('change' | 'state' | 'action' | 'capture' | 'connect', fn)`.

### Another controller

Write a layout like `layouts/ds4.js`: `controls` (id, standard-mapping `index`, `type`, `label`, `glyph`,
`anchor` on the drawing, `callout` label position, `side`), `svg()` returning the drawing (elements with
`data-ctl` light up, `.pk-cap[data-cap]` move with the sticks), `viewBox`, `sticks`, `travel`, `knee`.

### Browser notes

Chrome and Edge report the DualShock 4 with the standard mapping (USB or Bluetooth). Firefox on Linux does
not; the screen says so, and binding by pressing still works. Browsers hide gamepads until a button is
pressed while the page has focus.
