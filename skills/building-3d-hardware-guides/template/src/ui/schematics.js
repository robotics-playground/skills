// Small schematics for the viewport corner, one per circuit lesson. viewBox 220 x 140. Values from the build docs.

const line = (...points) => `<polyline points="${points.map((p) => p.join(',')).join(' ')}"/>`;
const text = (x, y, value, anchor = 'start', css = '') => `<text x="${x}" y="${y}" text-anchor="${anchor}" class="${css}">${value}</text>`;
const dot = (x, y) => `<circle cx="${x}" cy="${y}" r="2" class="fill"/>`;

function resistor(x, y, vertical, label, dashed = false) {
  const zig = vertical
    ? `M${x},${y} v6 l4,2 l-8,4 l8,4 l-8,4 l8,4 l-4,2 v6`
    : `M${x},${y} h6 l2,-4 l4,8 l4,-8 l4,8 l4,-8 l2,4 h6`;
  const labelPosition = vertical ? text(x + 8, y + 18, label) : text(x + 14, y - 8, label, 'middle');
  return `<path d="${zig}" ${dashed ? 'stroke-dasharray="3 2"' : ''}/>${labelPosition}`;
}

function ground(x, y) {
  return `<path d="M${x},${y} v4 M${x - 7},${y + 4} h14 M${x - 4},${y + 7} h8 M${x - 1.5},${y + 10} h3"/>`;
}

function rail(x, y, label) {
  return `<path d="M${x - 8},${y} h16 M${x},${y} v4"/>${text(x, y - 4, label, 'middle', 'small')}`;
}

function capacitor(x, y, label) {
  return `<path d="M${x},${y} v8 M${x - 7},${y + 8} h14 M${x - 7},${y + 12} h14 M${x},${y + 12} v8"/>${text(x + 10, y + 13, label)}`;
}

function npn(x, y) {
  return `<circle cx="${x}" cy="${y}" r="12"/><path d="M${x - 5},${y - 7} v14 M${x - 5},${y - 3} l8,-6 v-9 M${x - 5},${y + 3} l8,6 v9 M${x},${y + 7} l3,2 l-1,-3"/>`;
}

function block(x, y, width, label, sub = '') {
  return `<rect x="${x}" y="${y}" width="${width}" height="26" rx="4"/>${text(x + width / 2, y + (sub ? 12 : 17), label, 'middle', 'bold')}${sub ? text(x + width / 2, y + 22, sub, 'middle', 'small') : ''}`;
}

const arrow = (x1, y1, x2, y2) => `<path d="M${x1},${y1} L${x2},${y2}" marker-end="url(#arrow)"/>`;

const SCHEMATICS = {
  system: [
    block(6, 10, 64, 'MCU', 'GPIO3, GPIO4'),
    arrow(70, 23, 100, 23), text(85, 18, 'PWM', 'middle', 'small'),
    block(104, 10, 110, 'Board', 'Q1, Q2 switches'),
    block(6, 96, 64, '12 V', 'adapter'),
    arrow(70, 109, 100, 109),
    block(104, 96, 110, 'LED 1, LED 2', 'about 80 mA each'),
    arrow(159, 36, 159, 94),
  ].join(''),
  channel: [
    text(8, 52, 'GPIO3', 'start', 'bold'),
    line([40, 48], [52, 48]), resistor(52, 48, false, 'R1 470'),
    line([86, 48], [120, 48]), dot(100, 48),
    resistor(100, 48, true, 'R3'), ground(100, 84),
    npn(132, 48), line([120, 48], [127, 48]),
    rail(135, 8, '+12V'), line([135, 12], [135, 18]),
    `<rect x="127" y="18" width="16" height="10" rx="2"/>`, text(147, 26, 'LED', 'start', 'small'),
    line([135, 28], [135, 32]), ground(135, 64),
  ].join(''),
};

export function schematicSvg(name) {
  const body = SCHEMATICS[name];
  if (!body) return '';
  return `<svg class="schematic" viewBox="0 0 220 140" role="img" aria-label="Schematic">
    <defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="fill"/></marker></defs>
    <g class="ink">${body}</g></svg>`;
}
