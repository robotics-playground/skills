// SVG strings for each drawable kind. Pure: input a drawable (see scene.js), output markup.
// Colours are never written here: every element gets classes, and style.css maps them to CSS variables.

import { boxFaces, COS30, isoEllipse, project, SIN30, UNIT } from './projection.js';

const f = (n) => (Math.round(n * 10) / 10).toString();
const pts = (points) => points.map(([x, y]) => `${f(x)},${f(y)}`).join(' ');

/** Escape text for SVG/HTML. */
export function esc(text) {
  return String(text).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c]);
}

/** Approximate width of a chip with `text` at font size `size` (screen units). */
export function chipWidth(text, size = 12) {
  return Math.round(String(text).length * size * 0.6 + size * 1.3);
}

/** SVG transform that lays text flat on a face: 'left' (y = max plane), 'right' (x = max) or 'top'. */
export function faceMatrix(face, [sx, sy]) {
  if (face === 'top') return `matrix(${f(COS30)} ${SIN30} ${f(-COS30)} ${SIN30} ${f(sx)} ${f(sy)})`;
  if (face === 'right') return `matrix(${f(COS30)} ${-SIN30} 0 1 ${f(sx)} ${f(sy)})`;
  return `matrix(${f(COS30)} ${SIN30} 0 1 ${f(sx)} ${f(sy)})`;
}

function opacity(item) {
  return item.opacity < 0.999 ? ` opacity="${Math.round(Math.max(0, item.opacity) * 100) / 100}"` : '';
}

function faceLabel(item) {
  if (!item.text) return '';
  const { x, y, z, w, d, h } = item;
  if (item.face === 'top') {
    const size = Math.min(14, Math.max(9, Math.min(w, d) * UNIT * 0.32));
    const anchor = project([x + w / 2, y + d / 2, z + h]);
    return `<text class="iso-face-text on-top" font-size="${f(size)}" transform="${faceMatrix('top', anchor)}">${esc(item.text)}</text>`;
  }
  const size = Math.min(16, Math.max(9, h * UNIT * 0.36));
  const anchor = project([x + w / 2, y + d, z + h * 0.48]);
  return `<text class="iso-face-text" font-size="${f(size)}" transform="${faceMatrix('left', anchor)}">${esc(item.text)}</text>`;
}

/** Block or plate: top + two shaded side faces; hatching on the right face when `hatch`. */
export function blockSvg(item) {
  const faces = boxFaces(item);
  const classes = ['iso-block', `tone-${item.tone ?? 'idle'}`, item.kind === 'plate' ? 'plate' : '', item.hatch ? 'hatched' : '', item.dashed ? 'dashed' : '']
    .filter(Boolean).join(' ');
  return `<g class="${classes}" data-id="${esc(item.id)}"${opacity(item)}>`
    + `<polygon class="f-left" points="${pts(faces.left)}"/>`
    + `<polygon class="f-right" points="${pts(faces.right)}"/>`
    + `<polygon class="f-top" points="${pts(faces.top)}"/>`
    + faceLabel(item)
    + '</g>';
}

/** Small cube travelling between nodes (a message, a request). */
export function tokenSvg(item) {
  const faces = boxFaces(item);
  return `<g class="iso-token tone-${item.tone ?? 'active'}${item.hatch ? ' hatched' : ''}" data-id="${esc(item.id)}"${opacity(item)}>`
    + `<polygon class="f-left" points="${pts(faces.left)}"/>`
    + `<polygon class="f-right" points="${pts(faces.right)}"/>`
    + `<polygon class="f-top" points="${pts(faces.top)}"/>`
    + '</g>';
}

/** Empty queue slot on the floor. */
export function slotSvg(item) {
  const faces = boxFaces(item);
  return `<g class="iso-slot tone-${item.tone ?? 'idle'}" data-id="${esc(item.id)}"${opacity(item)}><polygon points="${pts(faces.top)}"/></g>`;
}

/** Arrow head triangle at screen point `tip` pointing along unit vector (ux, uy). */
export function arrowHead([tx, ty], ux, uy, size = 7) {
  const bx = tx - ux * size * 1.6;
  const by = ty - uy * size * 1.6;
  return [[tx, ty], [bx - uy * size, by + ux * size], [bx + uy * size, by - ux * size]];
}

/** Edge on the floor (or a stem between stacked boxes); arrow head in the middle points from → to. */
export function edgeSvg(item) {
  const a = project([item.x, item.y, item.z ?? 0]);
  const b = project([item.x2, item.y2, item.z2 ?? 0]);
  const length = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
  const ux = (b[0] - a[0]) / length;
  const uy = (b[1] - a[1]) / length;
  const mid = [(a[0] + b[0]) / 2 + ux * 6, (a[1] + b[1]) / 2 + uy * 6];
  const head = item.arrow && length > 24 ? `<polygon class="iso-arrow" points="${pts(arrowHead(mid, ux, uy))}"/>` : '';
  return `<g class="iso-edge tone-${item.tone ?? 'idle'}${item.dashed ? ' dashed' : ''}" data-id="${esc(item.id)}"${opacity(item)}>`
    + `<line x1="${f(a[0])}" y1="${f(a[1])}" x2="${f(b[0])}" y2="${f(b[1])}"/>${head}</g>`;
}

/** Halo on the floor around the current node. */
export function ringSvg(item) {
  const [cx, cy] = project([item.x, item.y, item.z ?? 0]);
  const { rx, ry } = isoEllipse(item.r);
  return `<ellipse class="iso-ring tone-${item.tone ?? 'active'}" data-id="${esc(item.id)}" cx="${f(cx)}" cy="${f(cy)}" rx="${f(rx)}" ry="${f(ry)}"${opacity(item)}/>`;
}

/** Screen-space label chip anchored at a world point, offset by (dx, dy); optional leader line. */
export function chipSvg(item) {
  const [ax, ay] = project([item.x, item.y, item.z ?? 0]);
  const size = item.kind === 'badge' ? 13 : 12.5;
  const width = chipWidth(item.text, size);
  const height = size + 8;
  const cx = ax + (item.dx ?? 0);
  const cy = ay + (item.dy ?? 0);
  const leader = item.leader ? `<line class="iso-leader" x1="${f(ax)}" y1="${f(ay)}" x2="${f(cx)}" y2="${f(cy)}"/><circle class="iso-leader-dot" cx="${f(ax)}" cy="${f(ay)}" r="2.5"/>` : '';
  const kind = item.kind === 'badge' ? 'iso-badge' : 'iso-chip';
  return `<g class="${kind} tone-${item.tone ?? 'plain'}" data-id="${esc(item.id)}"${opacity(item)}>${leader}`
    + `<rect x="${f(cx - width / 2)}" y="${f(cy - height / 2)}" width="${width}" height="${height}" rx="${item.kind === 'badge' ? 5 : 4}"/>`
    + `<text x="${f(cx)}" y="${f(cy)}" font-size="${size}">${esc(item.text)}</text></g>`;
}

/** Markup of one drawable. */
export function drawableSvg(item) {
  switch (item.kind) {
    case 'block':
    case 'plate': return blockSvg(item);
    case 'token': return tokenSvg(item);
    case 'slot': return slotSvg(item);
    case 'edge':
    case 'stem': return edgeSvg(item);
    case 'ring': return ringSvg(item);
    case 'chip':
    case 'badge': return chipSvg(item);
    default: return '';
  }
}

/** Screen points a drawable covers (for fitting the view box). */
export function drawablePoints(item) {
  if (item.kind === 'chip' || item.kind === 'badge') {
    const [ax, ay] = project([item.x, item.y, item.z ?? 0]);
    const half = chipWidth(item.text) / 2;
    const cx = ax + (item.dx ?? 0);
    const cy = ay + (item.dy ?? 0);
    return [[cx - half, cy - 12], [cx + half, cy + 12], [ax, ay]];
  }
  if (item.x2 !== undefined) return [project([item.x, item.y, item.z ?? 0]), project([item.x2, item.y2, item.z2 ?? 0])];
  if (item.kind === 'ring') {
    const [cx, cy] = project([item.x, item.y, item.z ?? 0]);
    const { rx, ry } = isoEllipse(item.r);
    return [[cx - rx, cy - ry], [cx + rx, cy + ry]];
  }
  const faces = boxFaces(item);
  return [...faces.top, ...faces.left, ...faces.right];
}

/** Iso grid lines on the floor from -n to n (screen line segments). */
export function gridSvg(n = 24, step = 1) {
  const lines = [];
  for (let i = -n; i <= n; i += step) {
    const a = project([i, -n, 0]);
    const b = project([i, n, 0]);
    const c = project([-n, i, 0]);
    const d = project([n, i, 0]);
    lines.push(`M${f(a[0])} ${f(a[1])}L${f(b[0])} ${f(b[1])}M${f(c[0])} ${f(c[1])}L${f(d[0])} ${f(d[1])}`);
  }
  return `<path class="iso-grid" d="${lines.join('')}"/>`;
}
