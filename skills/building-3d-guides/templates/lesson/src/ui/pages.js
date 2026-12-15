import { GUIDE } from '../data/guide.js';
import { NET_COLORS } from '../three/parts/wires.js';
import { hex, partTable } from './tables.js';

const legend = (colors) => Object.entries(colors).map(([name, color]) => `<li><span class="swatch" style="background:${hex(color)}"></span>${name}</li>`).join('');

export function lessonsPage(lessons, thumbnails) {
  return `<h2>Lessons</h2><div class="lesson-grid">${lessons.map((lesson, index) => `
    <button data-lesson="${lesson.id}"><img src="${thumbnails.get(lesson.id)}" alt="" /><b>${index + 1}. ${lesson.title}</b><small>${lesson.heading}</small></button>`).join('')}</div>`;
}

export function partsPage() {
  return `<h2>Parts list</h2>${partTable(null, { withTotal: true })}`;
}

export function referencePage() {
  return `<h2>Reference</h2><div class="reference-grid">
    <section><h3>Controls</h3><ul>
      <li>Drag with the left button, or <kbd>W</kbd> <kbd>A</kbd> <kbd>S</kbd> <kbd>D</kbd>: pan</li>
      <li>Right button drag: orbit, also under the board to see the solder side</li>
      <li>Flip button: jump to the view from below and back</li>
      <li><kbd>Q</kbd> / <kbd>R</kbd>: rotate 15°</li>
      <li><kbd>E</kbd>: exploded view on and off</li>
      <li><kbd>Space</kbd>: play or pause the steps · <kbd>←</kbd> / <kbd>→</kbd>: step back or forward</li>
      <li>Scroll: zoom</li>
      <li>Hover a part: its reference and value · click it: part card (<kbd>Esc</kbd> closes)</li>
      <li>Hover a row in Parts or Steps: only that part stays solid</li>
      <li>Add <code>?low=1</code> to the address for low quality (no shadows)</li>
    </ul></section>
    <section><h3>Build documents</h3><ul>${GUIDE.docs.map((path) => `<li><code>${path}</code></li>`).join('')}</ul></section>
    <section><h3>Board wire colours (this guide)</h3><ul>${legend(NET_COLORS)}</ul></section>
    <section><h3>Not verified yet</h3><ul>${GUIDE.openItems.map((item) => `<li>${item}</li>`).join('')}</ul></section>
  </div>`;
}
