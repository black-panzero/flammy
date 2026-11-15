// Autopilot: the phone looks through its camera and moves the robot. The seeing and deciding live in
// ./autopilot_view.js (perception + navigation); this screen only mounts that view and hands it the app's context:
//   autopilotView(ctx) -> { el, destroy }
//   ctx = { send(msg, droppable), on(type, fn) -> off, getState(), getDescriptor(), getLink(), sensors, video, cameraTurn }
// `video` is the camera stream's <video> element, or null until the camera is on (it is a getter: read it each time).
// `cameraTurn`: quarter turns (degrees, clockwise) that put the camera picture upright. 0 unless the phone is rotation
// locked and "Screen turn" in Settings is used: then the frames arrive on their side. The front camera needs the same
// turn as the screen, the rear camera the opposite one (it looks out of the other face of the phone).
import { el } from '../util.js';

export function autopilotScreen(app) {
  const body = el('div.ap-body');
  const root = el('section.autopilot', { 'aria-label': 'Autopilot' }, body);
  let view = null, state = 'idle';

  const ctx = {
    send: app.send,
    on: app.on,
    getState: () => app.robot,
    getDescriptor: () => app.desc,
    getLink: () => app.link,
    sensors: app.sensors,
    get video() { return app.sensors.video; },
    get cameraTurn() { const rot = app.face?.st?.rot || 0; return app.sensors.state.facing === 'user' ? rot : (360 - rot) % 360; },
    stop: () => app.stop(),
    toast: (t) => app.toast(t),
    goSettings: () => app.go('settings'),
  };
  function message(title, text) {
    body.replaceChildren(el('div.empty', el('h1.title', title), el('p.lead', text)));
  }
  async function mount() {
    if (state !== 'idle') return;
    state = 'loading';
    message('Autopilot', 'Getting ready.');
    try {
      const mod = await import('../autopilot_view.js');
      const make = mod.autopilotView || mod.default;
      if (typeof make !== 'function') throw new Error('autopilot_view.js has no autopilotView');
      view = make(ctx);
      if (!view?.el) throw new Error('autopilotView returned no element');
      body.replaceChildren(view.el);
      state = 'on';
    } catch (e) {
      console.warn('autopilot:', e);
      state = 'missing';
      message('Autopilot is not installed yet', 'When it is, the phone will look through its camera and move the robot around on its own. Driving by hand works on the Control page.');
    }
  }
  app.onStop(() => view?.stop?.());
  return { el: root, show: mount, paint() { view?.paint?.(); }, hide() { view?.hide?.(); } };
}
