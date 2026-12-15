// 24 x 24 stroke icons (path data), drawn for these templates. Add project icons with registerIcons().
const PATHS = {
  chip: 'M7 7h10v10H7z M10 10h4v4h-4z M9 3v4 M12 3v4 M15 3v4 M9 17v4 M12 17v4 M15 17v4 M3 9h4 M3 12h4 M3 15h4 M17 9h4 M17 12h4 M17 15h4',
  fan: 'M4 4h16v16H4z M12 12m-6 0a6 6 0 1 0 12 0a6 6 0 1 0-12 0 M12 12c0-3 1-5 3-5 M12 12c3 0 5 1 5 3 M12 12c0 3-1 5-3 5 M12 12c-3 0-5-1-5-3',
  cable: 'M3 17c4 0 4-10 9-10s5 10 9 10 M3 17h2 M19 17h2',
  box: 'M4 8l8-4 8 4v8l-8 4-8-4z M4 8l8 4 8-4 M12 12v8',
  bolt: 'M13 2L5 14h6l-1 8 8-12h-6z',
  usb: 'M12 3v14 M9 6l3-3 3 3 M12 11l-4-2v-2 M12 13l4-2V9 M10 17h4v4h-4z',
  key: 'M8 14m-4 0a4 4 0 1 0 8 0a4 4 0 1 0-8 0 M11 11l9-9 M16 6l3 3 M14 8l2 2',
  clock: 'M12 12m-9 0a9 9 0 1 0 18 0a9 9 0 1 0-18 0 M12 7v5l3 2',
  fuse: 'M2 12h4 M18 12h4 M6 9h12v6H6z M8 12h8',
  warning: 'M12 3l10 18H2z M12 10v5 M12 18v.5',
  plug: 'M9 2v6 M15 2v6 M6 8h12v4a6 6 0 0 1-12 0z M12 18v4',
  gauge: 'M4 18a8 8 0 1 1 16 0 M12 18l4-6 M8 18h8',
  wrench: 'M14 4a5 5 0 0 0-5 7l-6 6 3 3 6-6a5 5 0 0 0 7-5l-3 3-3-3 3-3z',
  pulse: 'M2 16h4V8h4v8h4V8h4v8h4',
  shield: 'M12 3l8 3v6c0 5-4 8-8 9-4-1-8-4-8-9V6z M9 12l2 2 4-4',
  resistor: 'M2 12h4l1-3 2 6 2-6 2 6 2-6 2 6 1-3h4',
  transistor: 'M12 12m-8 0a8 8 0 1 0 16 0a8 8 0 1 0-16 0 M2 12h7 M9 8v8 M9 10l6-4v-4 M9 14l6 4v4 M13 18l2 0 0-2',
  thermometer: 'M10 4a2 2 0 0 1 4 0v10a4 4 0 1 1-4 0z M12 9v8',
  tape: 'M4 8h16v8H4z M8 8v8 M16 8v8',
  cap: 'M2 12h8 M14 12h8 M10 6v12 M14 6v12',
  motor: 'M4 6h12v12H4z M16 10h5v4h-5 M7 9h6v6H7z',
  ruler: 'M3 17L17 3l4 4L7 21z M7 13l2 2 M10 10l2 2 M13 7l2 2',
  link: 'M9 15l6-6 M8 11l-2 2a3 3 0 0 0 4 4l2-2 M16 13l2-2a3 3 0 0 0-4-4l-2 2',
  home: 'M3 11l9-8 9 8 M5 9v11h5v-6h4v6h5V9',
  book: 'M4 4h6a3 3 0 0 1 2 1 3 3 0 0 1 2-1h6v15h-6a2 2 0 0 0-2 2 2 2 0 0 0-2-2H4z M12 5v16',
  list: 'M8 6h13 M8 12h13 M8 18h13 M3 6h1 M3 12h1 M3 18h1',
  info: 'M12 12m-9 0a9 9 0 1 0 18 0a9 9 0 1 0-18 0 M12 11v6 M12 7v.5',
  play: 'M7 4l13 8-13 8z',
  stop: 'M6 6h12v12H6z',
  copy: 'M9 9h11v11H9z M5 15H4V4h11v1',
  expand: 'M4 9V4h5 M20 9V4h-5 M4 15v5h5 M20 15v5h-5',
  rotateLeft: 'M4 4v6h6 M5 10a8 8 0 1 1 2 6',
  rotateRight: 'M20 4v6h-6 M19 10a8 8 0 1 0-2 6',
  minus: 'M5 12h14',
  plus: 'M12 5v14 M5 12h14',
  reset: 'M3 12a9 9 0 1 0 3-7 M3 4v5h5',
  labels: 'M4 4h10l6 6-10 10-6-6z M8 8h.5',
  close: 'M6 6l12 12 M18 6L6 18',
  chevronLeft: 'M15 5l-7 7 7 7',
  chevronRight: 'M9 5l7 7-7 7',
  check: 'M5 12l5 5 9-10',
  flip: 'M4 9h16 M4 15h16 M12 3v4 M10 5l2-2 2 2 M12 21v-4 M10 19l2 2 2-2',
  xray: 'M3 8l9-5 9 5-9 5z M3 12l9 5 9-5 M3 16l9 5 9-5',
  pause: 'M8 5v14 M16 5v14',
  stepBack: 'M6 5v14 M18 5l-9 7 9 7z',
  stepForward: 'M18 5v14 M6 5l9 7-9 7z',
  restart: 'M4 12a8 8 0 1 0 2.5-5.8 M4 4v5h5',
  explode: 'M9 9h6v6H9z M4 4l3 3 M20 4l-3 3 M4 20l3-3 M20 20l-3-3',
  layers: 'M12 3l9 5-9 5-9-5z M3 13l9 5 9-5',
  arrowLeft: 'M19 12H5 M11 6l-6 6 6 6',
  arrowRight: 'M5 12h14 M13 6l6 6-6 6',
  steps: 'M4 6h2 M4 12h2 M4 18h2 M9 6h11 M9 12h11 M9 18h11',
  sliders: 'M4 6h10 M18 6h2 M4 12h4 M12 12h8 M4 18h12 M20 18h0 M14 4v4 M8 10v4 M16 16v4',
  screw: 'M8 4h8v4H8z M10 8v12 M14 8v12 M10 11l4-1 M10 15l4-1 M10 19l4-1',
  extrusion: 'M6 3h12v18H6z M10 3v3h4V3 M10 21v-3h4v3 M6 8h3v3H6 M18 8h-3v3h3 M6 13h3v3H6 M18 13h-3v3h3',
};

/** Add or replace icons: { name: 'svg path data for a 24 x 24 view box' }. */
export function registerIcons(paths) {
  Object.assign(PATHS, paths);
}

/** Names of all known icons. */
export function iconNames() {
  return Object.keys(PATHS);
}

/** Inline SVG string of a stroke icon. Unknown names fall back to `info`. */
export function icon(name, size = 22) {
  const path = PATHS[name] ?? PATHS.info;
  return `<svg class="icon" width="${size}" height="${size}" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="${path}"/></svg>`;
}
