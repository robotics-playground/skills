// Isometric projection and geometry. All functions are pure.
//
// World axes: x and y on the floor, z up, in grid units. The viewer looks from (+x, +y, +z):
//   screen x = (x - y) · cos 30° · UNIT
//   screen y = ((x + y) · sin 30° - z) · UNIT
// So +x runs down-right on screen, +y runs down-left, +z runs straight up. Of a box, three faces show:
// top (z = max), left (y = max) and right (x = max).

export const COS30 = Math.sqrt(3) / 2;
export const SIN30 = 0.5;
/** Screen units per world unit before the SVG viewBox scales the drawing. */
export const UNIT = 40;

/** World point [x, y, z] → screen [sx, sy]. */
export function project([x, y, z = 0], unit = UNIT) {
  return [(x - y) * COS30 * unit, ((x + y) * SIN30 - z) * unit];
}

/** Box { x, y, z, w, d, h } (min corner + size along x, y, z) → its eight corners. */
export function boxCorners({ x, y, z = 0, w, d, h }) {
  const corners = [];
  for (const cx of [x, x + w]) for (const cy of [y, y + d]) for (const cz of [z, z + h]) corners.push([cx, cy, cz]);
  return corners;
}

/** Screen polygons of the three visible faces of a box: { top, left, right }, each four [sx, sy] points. */
export function boxFaces({ x, y, z = 0, w, d, h }, unit = UNIT) {
  const x1 = x + w;
  const y1 = y + d;
  const z1 = z + h;
  const p = (point) => project(point, unit);
  return {
    top: [p([x, y, z1]), p([x1, y, z1]), p([x1, y1, z1]), p([x, y1, z1])],
    left: [p([x, y1, z1]), p([x1, y1, z1]), p([x1, y1, z]), p([x, y1, z])],
    right: [p([x1, y1, z1]), p([x1, y, z1]), p([x1, y, z]), p([x1, y1, z])],
  };
}

/** Signed area of a screen polygon (positive = clockwise on screen, where y points down). */
export function polygonArea(points) {
  let sum = 0;
  for (let i = 0; i < points.length; i += 1) {
    const [x1, y1] = points[i];
    const [x2, y2] = points[(i + 1) % points.length];
    sum += x1 * y2 - x2 * y1;
  }
  return sum / 2;
}

/** Half axes of the screen ellipse of a floor circle with world radius r: { rx, ry }. */
export function isoEllipse(r, unit = UNIT) {
  return { rx: r * Math.SQRT2 * COS30 * unit, ry: r * Math.SQRT2 * SIN30 * unit };
}

/** Screen bounds of points: { minX, minY, maxX, maxY }. */
export function bounds(points) {
  const box = { minX: Infinity, minY: Infinity, maxX: -Infinity, maxY: -Infinity };
  for (const [x, y] of points) {
    box.minX = Math.min(box.minX, x);
    box.minY = Math.min(box.minY, y);
    box.maxX = Math.max(box.maxX, x);
    box.maxY = Math.max(box.maxY, y);
  }
  return box;
}

/** SVG viewBox [x, y, width, height] around screen points with padding. */
export function fitViewBox(points, pad = 24) {
  if (!points.length) return [-100, -100, 200, 200];
  const { minX, minY, maxX, maxY } = bounds(points);
  return [minX - pad, minY - pad, maxX - minX + pad * 2, maxY - minY + pad * 2];
}

/**
 * Where the segment from → to (floor points [x, y]) leaves the rectangle { x, y, w, d } grown by `margin`.
 * `from` is inside the rectangle. Returns [x, y]; returns `from` when `to` is inside too.
 */
export function exitPoint(from, to, rect, margin = 0) {
  const [fx, fy] = from;
  const dx = to[0] - fx;
  const dy = to[1] - fy;
  const x0 = rect.x - margin;
  const x1 = rect.x + rect.w + margin;
  const y0 = rect.y - margin;
  const y1 = rect.y + rect.d + margin;
  let t = Infinity;
  if (dx > 0) t = Math.min(t, (x1 - fx) / dx);
  if (dx < 0) t = Math.min(t, (x0 - fx) / dx);
  if (dy > 0) t = Math.min(t, (y1 - fy) / dy);
  if (dy < 0) t = Math.min(t, (y0 - fy) / dy);
  if (!Number.isFinite(t) || t >= 1) return [fx, fy];
  return [fx + dx * t, fy + dy * t];
}

/** Draw order layers: floor plates, then edges and rings, then solid things (depth sorted), then labels. */
export const LAYERS = { plate: 0, slot: 0, edge: 1, ring: 1, block: 2, token: 2, stem: 2, chip: 3, badge: 3 };

/**
 * Depth key of a drawable: the sum of its centre coordinates. In this view a bigger x + y + z is nearer
 * the viewer, so it is drawn later. Edges and stems use the middle of their two ends.
 */
export function depthKey(item) {
  if (item.x2 !== undefined) return (item.x + item.x2 + item.y + item.y2 + (item.z ?? 0) + (item.z2 ?? 0)) / 2;
  return item.x + (item.w ?? 0) / 2 + item.y + (item.d ?? 0) / 2 + (item.z ?? 0) + (item.h ?? 0) / 2;
}

/** New array in draw order: by layer, then depth key, then original order (stable). */
export function sortByDepth(items) {
  return items
    .map((item, index) => ({ item, index, layer: LAYERS[item.kind] ?? 2, key: depthKey(item) }))
    .sort((a, b) => a.layer - b.layer || a.key - b.key || a.index - b.index)
    .map((entry) => entry.item);
}
