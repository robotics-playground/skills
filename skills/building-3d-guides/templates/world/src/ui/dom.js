// Small DOM helpers shared by the panels.
import { registerIcons } from '@core/icons.js';

// Project icons (24 x 24 stroke paths), drawn for this shell.
registerIcons({
  search: 'M11 11m-7 0a7 7 0 1 0 14 0a7 7 0 1 0-14 0 M16 16l5 5',
  bell: 'M6 16v-5a6 6 0 0 1 12 0v5l2 2H4z M10 20a2 2 0 0 0 4 0',
  robot: 'M4 9h16v8H4z M7 17v2 M17 17v2 M9 9V6h6v3 M12 6V4 M8 13h.5 M15.5 13h.5',
  tugger: 'M2 15h7v-5H2z M9 13h2 M11 11h5v4h-5z M16 13h2 M18 11h4v4h-4z M4 17v1 M7 17v1 M13 17v1 M20 17v1',
  rack: 'M5 3v18 M19 3v18 M5 8h14 M5 14h14 M5 20h14 M8 5h3v3H8z M13 11h3v3h-3z M8 17h3v3H8z',
  station: 'M3 12h18 M6 12v8 M18 12v8 M14 4h6v5h-6z M17 9v3 M6 9h5v3H6z',
  staging: 'M3 7h18v12H3z M3 7l3-3h12l3 3 M8 11h3v3H8z M13 11h3v3h-3z',
  conveyor: 'M3 15h18 M3 18h18 M6 15v3 M10 15v3 M14 15v3 M18 15v3 M7 8h5v7H7z M13 10h4v5h-4z',
  site: 'M3 21V9l9-5 9 5v12 M8 21v-6h8v6 M3 21h18',
  target: 'M12 12m-7 0a7 7 0 1 0 14 0a7 7 0 1 0-14 0 M12 2v4 M12 18v4 M2 12h4 M18 12h4 M12 12h.5',
  quality: 'M4 20h16 M6 16h3v4H6z M11 12h3v8h-3z M16 7h3v13h-3z',
  keyboard: 'M3 6h18v12H3z M7 10h.5 M11 10h.5 M15 10h.5 M7 14h10',
  chevronDown: 'M6 9l6 6 6-6',
  job: 'M8 4h8v3H8z M6 6H5v15h14V6h-1 M9 12h6 M9 16h4',
  speed: 'M4 6l7 6-7 6z M12 6l7 6-7 6z',
  battery: 'M3 8h15v8H3z M18 11h2v2h-2 M6 11h6',
  route: 'M6 19a2 2 0 1 0 0-.1 M18 5a2 2 0 1 0 0-.1 M8 19h7a3 3 0 0 0 0-6H9a3 3 0 0 1 0-6h7',
  logo: 'M12 3l8 9-8 9-8-9z M12 8l4 4-4 4-4-4z',
});

/** Escape text for innerHTML. */
export const escape = (value) => String(value ?? '').replace(/[&<>"']/g, (char) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[char]);

/** Status pill. Tones: green, blue, amber, grey, red. */
export const pill = (text, tone = 'grey') => `<span class="pill ${tone}">${escape(text)}</span>`;

/** Mini progress bar, value 0..1. */
export const bar = (value, tone = '') => `<span class="mini-bar ${tone}"><i style="width:${Math.round(Math.max(0, Math.min(1, value ?? 0)) * 100)}%"></i></span>`;

/** Battery colour tone. */
export const batteryTone = (percent) => (percent < 30 ? 'red' : percent < 50 ? 'amber' : 'green');

/** Set innerHTML only when it changed (keeps hover and focus when nothing changed). */
export function setHtml(element, html) {
  if (element.__html !== html) {
    element.innerHTML = html;
    element.__html = html;
  }
}

/**
 * Keyed rows: one child element per item, kept across renders (so clicks and hover survive updates).
 * `render(item) -> inner HTML`; `create()` makes the element (default <tr>).
 */
export function syncRows(container, items, key, render, create = () => document.createElement('tr')) {
  const existing = new Map([...container.children].map((child) => [child.dataset.ref, child]));
  let previous = null;
  for (const item of items) {
    const ref = key(item);
    let row = existing.get(ref);
    if (!row) {
      row = create();
      row.dataset.ref = ref;
      row.tabIndex = 0;
    }
    existing.delete(ref);
    setHtml(row, render(item));
    const expected = previous ? previous.nextSibling : container.firstChild;
    if (row !== expected) container.insertBefore(row, expected);
    previous = row;
  }
  for (const row of existing.values()) row.remove();
}

/**
 * Activate `[data-ref]` elements inside `container` on pointerdown (so a re-render between press and release
 * cannot swallow the click) and on Enter / Space for keyboard users.
 */
export function onActivate(container, handler, selector = '[data-ref]') {
  container.addEventListener('pointerdown', (event) => {
    if (event.button !== 0) return;
    const target = event.target.closest(selector);
    if (target && container.contains(target)) handler(target.dataset.ref, target, event);
  });
  container.addEventListener('keydown', (event) => {
    if (event.key !== 'Enter' && event.key !== ' ') return;
    const target = event.target.closest(selector);
    if (!target || !container.contains(target)) return;
    event.preventDefault();
    handler(target.dataset.ref, target, event);
  });
}

/** mm:ss for a duration in seconds. */
export function duration(seconds) {
  const s = Math.max(0, Math.round(seconds));
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
}
