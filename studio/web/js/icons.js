// Hand-placed 20px icons, 1.5px stroke, round caps. No icon font.
const P = {
  // rail
  live: '<circle cx="10" cy="10" r="2.25"/><path d="M5.6 5.6a6.2 6.2 0 0 0 0 8.8M14.4 5.6a6.2 6.2 0 0 1 0 8.8M3.2 3.2a9.6 9.6 0 0 0 0 13.6M16.8 3.2a9.6 9.6 0 0 1 0 13.6"/>',
  tune: '<path d="M4 3.5v13M10 3.5v13M16 3.5v13"/><rect x="2.5" y="11" width="3" height="3" rx="1" fill="currentColor"/><rect x="8.5" y="5.5" width="3" height="3" rx="1" fill="currentColor"/><rect x="14.5" y="9" width="3" height="3" rx="1" fill="currentColor"/>',
  missions: '<path d="M4.5 17.5V3"/><path d="M4.5 3.5h9.2l-1.9 3.2 1.9 3.3H4.5"/>',
  simulate: '<path d="M10 2.75 16.5 6.5v7L10 17.25 3.5 13.5v-7z"/><path d="M3.8 6.7 10 10.2l6.2-3.5M10 10.2v6.8"/>',
  builder: '<path d="M11.9 3.4a3.6 3.6 0 0 0-4.4 4.6L3 12.5a1.8 1.8 0 0 0 2.5 2.5L10 10.5a3.6 3.6 0 0 0 4.6-4.4l-2.3 2.3-2.2-.5-.5-2.2z"/>',
  logs: '<path d="M7 5h9.5M7 10h9.5M7 15h6"/><path d="M3.5 5h.01M3.5 10h.01M3.5 15h.01" stroke-width="2"/>',
  overview: '<rect x="3" y="3" width="6" height="7.5" rx="1.75"/><rect x="11" y="3" width="6" height="4.5" rx="1.75"/><rect x="3" y="12.5" width="6" height="4.5" rx="1.75"/><rect x="11" y="9.5" width="6" height="7.5" rx="1.75"/>',
  setup: '<path d="M8.5 5.5h8M8.5 10h8M8.5 14.5h8"/><path d="m3 5.5 1.25 1.25L6.5 4.5M3 10l1.25 1.25L6.5 9"/><circle cx="4.5" cy="14.5" r="1.4"/>',
  robots: '<rect x="3" y="3" width="5.75" height="5.75" rx="1.75"/><rect x="11.25" y="3" width="5.75" height="5.75" rx="1.75"/><rect x="3" y="11.25" width="5.75" height="5.75" rx="1.75"/><path d="M14.1 11.75v4.75M11.75 14.1h4.75"/>',
  folder: '<path d="M2.75 6a1.75 1.75 0 0 1 1.75-1.75h3.2l1.6 1.75h6.2A1.75 1.75 0 0 1 17.25 7.75v6.75a1.75 1.75 0 0 1-1.75 1.75h-11A1.75 1.75 0 0 1 2.75 14.5z"/>',
  arrowRight: '<path d="M4 10h11.5M11 5.5l4.5 4.5-4.5 4.5"/>',
  arena: '<path d="M2.5 16.25h15"/><path d="m3.25 16.25 4.5-7 3.25 4.5 2.25-3 3.5 5.5"/><circle cx="13.75" cy="5.25" r="1.75"/>',
  // ui
  search: '<circle cx="9" cy="9" r="5.25"/><path d="m13 13 3.75 3.75"/>',
  command: '<path d="M7 7h6v6H7z"/><path d="M7 7V5.5A2 2 0 1 0 5 7.5h2M13 7V5.5A2 2 0 1 1 15 7.5h-2M7 13v1.5A2 2 0 1 1 5 12.5h2M13 13v1.5a2 2 0 1 0 2-2h-2"/>',
  sun: '<circle cx="10" cy="10" r="3.25"/><path d="M10 2.5v1.5M10 16v1.5M2.5 10H4M16 10h1.5M4.7 4.7l1 1M14.3 14.3l1 1M4.7 15.3l1-1M14.3 5.7l1-1"/>',
  moon: '<path d="M16 12.2A6.5 6.5 0 0 1 7.8 4a6.5 6.5 0 1 0 8.2 8.2z"/>',
  auto: '<circle cx="10" cy="10" r="6.5"/><path d="M10 3.5v13" /><path d="M10 3.5a6.5 6.5 0 0 1 0 13z" fill="currentColor" stroke="none"/>',
  phone: '<rect x="6" y="2.75" width="8" height="14.5" rx="2"/><path d="M9 14.75h2"/>',
  phoneOff: '<rect x="6" y="2.75" width="8" height="14.5" rx="2"/><path d="M3.5 3.5l13 13"/>',
  link: '<path d="M8.5 11.5a3 3 0 0 0 4.2 0l2.6-2.6a3 3 0 0 0-4.2-4.2l-.9.9"/><path d="M11.5 8.5a3 3 0 0 0-4.2 0l-2.6 2.6a3 3 0 0 0 4.2 4.2l.9-.9"/>',
  wifi: '<path d="M3 8a10 10 0 0 1 14 0"/><path d="M5.5 10.6a6.4 6.4 0 0 1 9 0"/><path d="M8 13.2a2.8 2.8 0 0 1 4 0"/><circle cx="10" cy="15.6" r=".6" fill="currentColor"/>',
  usb: '<path d="M10 2.5v12"/><path d="M7.5 5 10 2.5 12.5 5"/><path d="M10 11.5 6 9V7"/><path d="m10 9.5 4-2V6"/><circle cx="10" cy="15.8" r="1.6"/><rect x="5" y="5.4" width="2" height="1.6" rx=".3"/><circle cx="14" cy="5.6" r=".9"/>',
  bluetooth: '<path d="m6 6.5 8 7-4 3.5v-14l4 3.5-8 7"/>',
  plus: '<path d="M10 4.5v11M4.5 10h11"/>',
  trash: '<path d="M4 6h12M8 6V4.5h4V6M5.5 6l.7 9.6a1.5 1.5 0 0 0 1.5 1.4h4.6a1.5 1.5 0 0 0 1.5-1.4L14.5 6"/>',
  pencil: '<path d="M12.8 4.2a1.8 1.8 0 0 1 2.5 2.5L7 15l-3.25.75L4.5 12.5z"/>',
  copy: '<rect x="7" y="7" width="9.5" height="9.5" rx="2"/><path d="M13 7V5.5a2 2 0 0 0-2-2H5.5a2 2 0 0 0-2 2V11a2 2 0 0 0 2 2H7"/>',
  check: '<path d="m4.5 10.5 3.5 3.5 7.5-8"/>',
  x: '<path d="m5.5 5.5 9 9M14.5 5.5l-9 9"/>',
  play: '<path d="M6.5 4.6v10.8a.6.6 0 0 0 .9.5l8.6-5.4a.6.6 0 0 0 0-1L7.4 4.1a.6.6 0 0 0-.9.5z"/>',
  stop: '<rect x="5" y="5" width="10" height="10" rx="2"/>',
  pause: '<path d="M7 4.5v11M13 4.5v11"/>',
  reset: '<path d="M4 10a6 6 0 1 0 1.8-4.3"/><path d="M4 3.5v3.2h3.2"/>',
  push: '<path d="M3 10h9"/><path d="m9 6.5 3.5 3.5L9 13.5"/><path d="M16 4v12"/>',
  record: '<circle cx="10" cy="10" r="6.5"/><circle cx="10" cy="10" r="3" fill="currentColor"/>',
  chevron: '<path d="m7.5 4.5 5.5 5.5-5.5 5.5"/>',
  chevronDown: '<path d="m5 7.5 5 5 5-5"/>',
  gamepad: '<path d="M6 6h8a4 4 0 0 1 4 4.4l-.4 3.6a2.2 2.2 0 0 1-3.9 1.1L12.2 13H7.8l-1.5 2.1A2.2 2.2 0 0 1 2.4 14L2 10.4A4 4 0 0 1 6 6z"/><path d="M6.5 8.5v3M5 10h3"/><path d="M13.5 9.2h.01M15 11h.01" stroke-width="2"/>',
  external: '<path d="M11 3.5h5.5V9M16.5 3.5 9 11"/><path d="M14 11.5v3a2 2 0 0 1-2 2H5.5a2 2 0 0 1-2-2V8a2 2 0 0 1 2-2h3"/>',
  camera: '<path d="M3 7a2 2 0 0 1 2-2h1.5l1.2-1.5h4.6L13.5 5H15a2 2 0 0 1 2 2v7a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2z"/><circle cx="10" cy="10.5" r="3"/>',
  doc: '<path d="M5 3.5h6.5L15 7v9.5H5z"/><path d="M11.5 3.5V7H15M7.5 10.5h5M7.5 13.5h5"/>',
  download: '<path d="M10 3.5v9M6.25 9l3.75 3.75L13.75 9"/><path d="M3.75 14v2.5h12.5V14"/>',
  layers: '<path d="m10 3.25 7 3.5-7 3.5-7-3.5z"/><path d="m3 10.25 7 3.5 7-3.5M3 13.5l7 3.5 7-3.5"/>',
  octagon: '<path d="M7 2.75h6L17.25 7v6L13 17.25H7L2.75 13V7z"/><path d="M7.5 10h5"/>',
  arm: '<path d="M10 3v6"/><path d="M6 5.5a6 6 0 1 0 8 0"/>',
  battery: '<rect x="2.5" y="6" width="13" height="8" rx="2"/><path d="M17.5 8.5v3"/>',
  route: '<circle cx="4.5" cy="15.5" r="1.75"/><circle cx="15.5" cy="4.5" r="1.75"/><path d="M6.25 15.5H12a2.75 2.75 0 0 0 0-5.5H8a2.75 2.75 0 0 1 0-5.5h5.75"/>',
  block: '<rect x="3.5" y="3.5" width="13" height="13" rx="2"/><path d="m3.9 9.5 5.6-5.6M3.9 15l11.1-11.1M9 16.1l7.1-7.1M14.5 16.1l1.6-1.6"/>',
  eraser: '<path d="m8.2 16.5-4.4-4.4a1.5 1.5 0 0 1 0-2.1l6.1-6.1a1.5 1.5 0 0 1 2.1 0l4.2 4.2a1.5 1.5 0 0 1 0 2.1l-6.3 6.3z"/><path d="m6.9 7 6.1 6.1M8.2 16.5h8.3"/>',
  hand: '<path d="M10 2.5v15M2.5 10h15"/><path d="m7.8 4.7 2.2-2.2 2.2 2.2M7.8 15.3l2.2 2.2 2.2-2.2M4.7 7.8 2.5 10l2.2 2.2M15.3 7.8l2.2 2.2-2.2 2.2"/>',
  undo: '<path d="M4 8.5h7.5a4 4 0 0 1 0 8H8"/><path d="m7 5.5-3 3 3 3"/>',
  fit: '<path d="M3.5 7.5v-4h4M16.5 7.5v-4h-4M3.5 12.5v4h4M16.5 12.5v4h-4"/><rect x="7.5" y="7.5" width="5" height="5" rx="1"/>',
  save: '<path d="M4.5 3.5h9l3 3v10h-12z"/><path d="M7 3.5v4h5.5v-4M7 16.5v-5h6v5"/>',
  pin: '<path d="M10 17.5s5.5-5 5.5-9.2a5.5 5.5 0 0 0-11 0c0 4.2 5.5 9.2 5.5 9.2z"/><circle cx="10" cy="8.3" r="2"/>',
  chip: '<rect x="5" y="5" width="10" height="10" rx="1.5"/><path d="M8 2.5V5M12 2.5V5M8 15v2.5M12 15v2.5M2.5 8H5M2.5 12H5M15 8h2.5M15 12h2.5"/>',
  flash: '<path d="M11 2.5 4.5 11H10l-1 6.5 6.5-8.5H10z"/>',
  wave: '<path d="M2.5 10h2l2-5 3 10 3-8 2 3h3"/>',
  target: '<circle cx="10" cy="10" r="6.5"/><circle cx="10" cy="10" r="2.5"/>',
  sparkle: '<circle cx="12.5" cy="7.5" r="3.25"/><path d="M4.5 15.5h.01M7 11.5h.01M4 8.5h.01M9 16h.01M15.5 14h.01M7.5 4.5h.01" stroke-width="2"/>',
  info: '<circle cx="10" cy="10" r="7"/><path d="M10 9v4.5M10 6.5h.01" stroke-width="1.75"/>',
  scale: '<path d="M10 3.5v13M5.5 16.5h9M4 6.5h12"/><path d="M4 6.5 2 11a2.2 2.2 0 0 0 4 0zM16 6.5 14 11a2.2 2.2 0 0 0 4 0z"/>',
  mic: '<rect x="7.5" y="2.75" width="5" height="9" rx="2.5"/><path d="M4.75 9.5a5.25 5.25 0 0 0 10.5 0M10 14.75v2.5"/>',
  door: '<path d="M5 17V3.5h10V17M3 17h14"/><path d="M12 10h.01" stroke-width="2"/>',
  orbit: '<ellipse cx="10" cy="10" rx="7.25" ry="3.25"/><path d="M10 2.75v14.5" opacity=".55"/><path d="m15.2 5.6 1.9.9-.6 2"/>',
  drive: '<circle cx="10" cy="10" r="6.75"/><circle cx="10" cy="10" r="2.25"/><path d="M10 3.25v4.5"/>',
};

export function icon(name, cls = '') {
  const NS = 'http://www.w3.org/2000/svg';
  const s = document.createElementNS(NS, 'svg');
  s.setAttribute('viewBox', '0 0 20 20');
  s.setAttribute('fill', 'none');
  s.setAttribute('stroke', 'currentColor');
  s.setAttribute('stroke-width', '1.5');
  s.setAttribute('stroke-linecap', 'round');
  s.setAttribute('stroke-linejoin', 'round');
  s.setAttribute('aria-hidden', 'true');
  if (cls) s.setAttribute('class', cls);
  s.innerHTML = P[name] || P.sparkle;
  return s;
}

// Flamy's face mark: two warm-white eyes on black (the brand, not an icon).
export function faceMark(blink = false) {
  const NS = 'http://www.w3.org/2000/svg';
  const s = document.createElementNS(NS, 'svg');
  s.setAttribute('viewBox', '0 0 22 14');
  s.setAttribute('aria-hidden', 'true');
  s.innerHTML = blink
    ? '<rect x="2" y="6" width="6" height="2" rx="1" fill="#FFF4E8"/><rect x="14" y="6" width="6" height="2" rx="1" fill="#FFF4E8"/>'
    : '<rect x="2" y="1" width="6" height="12" rx="3" fill="#FFF4E8"/><rect x="14" y="1" width="6" height="12" rx="3" fill="#FFF4E8"/>';
  return s;
}
