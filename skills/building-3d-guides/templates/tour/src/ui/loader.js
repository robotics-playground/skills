// Loader as content: a plotted line drawing of the arm (side elevation from the real link lengths) and a build
// log with the measured time of every build stage. `step(name, ms)` adds a line; `done()` fades it out.
import { LENGTHS, PRODUCT } from '../data/product.js';
import { forward } from '../sim/kinematics.js';

function armDrawing() {
  // Side elevation of the home-ish pose, scaled into a 300 x 220 box (1 unit = 1 mm * 0.55).
  const q = [0, 70, -95, -65];
  const { planar } = forward(q);
  const s = 0.55;
  const X = (r) => 60 + r * s;
  const Y = (z) => 200 - z * s;
  const p = (point) => `${X(point[0]).toFixed(1)},${Y(point[1]).toFixed(1)}`;
  const link = (a, b, w) => {
    const dx = b[0] - a[0];
    const dz = b[1] - a[1];
    const length = Math.hypot(dx, dz);
    const nx = (-dz / length) * w;
    const nz = (dx / length) * w;
    return `M${p([a[0] + nx, a[1] + nz])} L${p([b[0] + nx, b[1] + nz])} M${p([a[0] - nx, a[1] - nz])} L${p([b[0] - nx, b[1] - nz])}`;
  };
  const circle = (point, r) => `<circle cx="${X(point[0]).toFixed(1)}" cy="${Y(point[1]).toFixed(1)}" r="${(r * s).toFixed(1)}"/>`;
  return `<svg viewBox="0 0 300 220" class="plot" aria-hidden="true">
    <g class="grid">${Array.from({ length: 13 }, (_, i) => `<line x1="${i * 25}" y1="0" x2="${i * 25}" y2="220"/>`).join('')}
      ${Array.from({ length: 9 }, (_, i) => `<line x1="0" y1="${i * 27.5}" x2="300" y2="${i * 27.5}"/>`).join('')}</g>
    <g class="draw">
      <path d="M10 200 H290"/>
      <rect x="${X(-75)}" y="${Y(40)}" width="${150 * s}" height="${36 * s}" rx="3"/>
      <rect x="${X(-50)}" y="${Y(57.5)}" width="${100 * s}" height="${17 * s}"/>
      <path d="M${X(-22)} ${Y(57.5)} V${Y(LENGTHS.h0)} M${X(22)} ${Y(57.5)} V${Y(LENGTHS.h0)}"/>
      <path d="${link(planar.shoulder, planar.elbow, 16)}"/>
      <path d="${link(planar.elbow, planar.wrist, 13)}"/>
      <path d="${link(planar.wrist, planar.tcp, 9)}"/>
      ${circle(planar.shoulder, 16)}${circle(planar.elbow, 13)}${circle(planar.wrist, 10)}
      <path class="accent" d="M${p(planar.tcp)} m-6 0 h12 m-6 -6 v12"/>
    </g>
    <text x="10" y="16">${PRODUCT.code} · SIDE ELEVATION · PLOT</text>
  </svg>`;
}

export function createLoader(element) {
  element.innerHTML = `<div class="loader-sheet">
    <header><b>${PRODUCT.family} <em>//</em> ${PRODUCT.code}</b><span>${PRODUCT.drawing} · PLOTTING</span></header>
    <div class="loader-body">${armDrawing()}<ol class="log" id="build-log"></ol></div>
    <footer><div class="bar"><i id="build-bar"></i></div><span id="build-pct">0 %</span></footer>
  </div>`;
  const log = element.querySelector('#build-log');
  const bar = element.querySelector('#build-bar');
  const pct = element.querySelector('#build-pct');
  let count = 0;
  let total = 0;
  const lines = [];
  return {
    expect(stages) { total = stages; },
    step(name, ms) {
      count += 1;
      lines.push({ name, ms });
      const item = document.createElement('li');
      item.innerHTML = `<span>${name}</span><b>${ms < 10 ? ms.toFixed(1) : Math.round(ms)} MS</b>`;
      log.append(item);
      const progress = total ? Math.min(1, count / total) : 0;
      bar.style.width = `${(progress * 100).toFixed(0)}%`;
      pct.textContent = `${Math.round(progress * 100)} %`;
    },
    lines,
    done() {
      bar.style.width = '100%';
      pct.textContent = '100 %';
      element.classList.add('done');
      setTimeout(() => { element.hidden = true; }, 700);
    },
  };
}
