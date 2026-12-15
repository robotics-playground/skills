// Scene state → flat list of drawables, and the tween between two lists. Pure (no DOM).
//
// A lesson step holds a full scene state:
// {
//   nodes:  [{ id, at: [x, y, z?], size: [w, d, h], text, face: 'left'|'top', tone, hatch, flat, ghost,
//              badge, ring, caption }],
//   edges:  [{ id, from, to, tone, dashed, arrow = true, text, offset, stem }],
//   tokens: [{ id, on: edgeId, t } | { id, onNode: nodeId, slot } | { id, at: [x, y, z] }, tone, size }],
//   queues: [{ id, at: [x, y], slots, dir: 'x' | 'y' | [dx, dy], step, items: [{ id, tone }], text }],
//           items[0] sits in slot 0 (put slot 0 next to the consumer: the front of the queue).
//   chips:  [{ id, anchor: nodeId | at: [x, y, z], text, tone, dx, dy, leader }],
//   highlight: [ids of nodes, edges, tokens],   // tone 'active' + hatching
// }
// Ids are stable across steps: a token with the same id in two steps slides from one place to the other.

import { exitPoint } from './projection.js';

export const TONES = ['idle', 'active', 'warn', 'ok', 'ink', 'ghost'];
export const TOKEN_SIZE = 0.55;
const SLOT = 0.86;
const SLOT_GAP = 1.0;
const NUMERIC = ['x', 'y', 'z', 'w', 'd', 'h', 'x2', 'y2', 'z2', 'r', 'opacity', 'dx', 'dy'];

function boxOf(node) {
  const [x, y, z = 0] = node.at;
  const [w, d, h] = node.size ?? [2, 2, 1.2];
  return { x, y, z, w, d, h };
}

function centre(box) {
  return [box.x + box.w / 2, box.y + box.d / 2, box.z + box.h / 2];
}

/** Floor segment of an edge between two boxes, clipped to their footprints (+ margin) and shifted by offset. */
export function edgeEnds(a, b, { offset = 0, margin = 0.18 } = {}) {
  const [ax, ay] = centre(a);
  const [bx, by] = centre(b);
  const length = Math.hypot(bx - ax, by - ay) || 1;
  // Perpendicular shift (for two parallel edges such as request and response).
  const px = (-(by - ay) / length) * offset;
  const py = ((bx - ax) / length) * offset;
  const from = [ax + px, ay + py];
  const to = [bx + px, by + py];
  const start = exitPoint(from, to, a, margin);
  const end = exitPoint(to, from, b, margin);
  return { x: start[0], y: start[1], x2: end[0], y2: end[1] };
}

/** Every id a scene defines (nodes, edges, tokens, queue items, chips), for validation and lookups. */
export function sceneIds(scene) {
  return {
    nodes: new Set((scene.nodes ?? []).map((n) => n.id)),
    edges: new Set((scene.edges ?? []).map((e) => e.id)),
    tokens: new Set([
      ...(scene.tokens ?? []).map((t) => t.id),
      ...(scene.queues ?? []).flatMap((q) => q.items.map((item) => item.id)),
    ]),
    queues: new Set((scene.queues ?? []).map((q) => q.id)),
    chips: new Set((scene.chips ?? []).map((c) => c.id)),
  };
}

/** Scene state → drawables: plain objects with `kind`, numeric fields (tweened) and style fields. */
export function resolveScene(scene) {
  const highlight = new Set(scene.highlight ?? []);
  const boxes = new Map();
  const out = [];
  const tone = (item) => (highlight.has(item.id) ? 'active' : item.tone ?? 'idle');
  const hatch = (item) => item.hatch ?? highlight.has(item.id);

  for (const node of scene.nodes ?? []) {
    const box = boxOf(node);
    boxes.set(node.id, box);
    out.push({
      id: node.id, kind: node.flat ? 'plate' : 'block', ...box, opacity: node.ghost ? 0.35 : 1,
      tone: tone(node), hatch: hatch(node), text: node.text ?? '', face: node.face ?? (node.flat ? 'top' : 'left'),
      dashed: Boolean(node.ghost),
    });
    if (node.ring || highlight.has(node.id) && node.ring !== false && !node.flat) {
      const [cx, cy] = centre(box);
      out.push({ id: `${node.id}:ring`, kind: 'ring', x: cx, y: cy, z: box.z, r: Math.max(box.w, box.d) * 0.78, opacity: 1, tone: 'active' });
    }
    if (node.badge !== undefined && node.badge !== null && node.badge !== '') {
      // Above the top face; for nodes labelled on top, at the left corner so the label stays readable.
      const onTop = (node.face ?? (node.flat ? 'top' : 'left')) === 'top';
      const [cx, cy] = onTop ? [box.x, box.y + box.d] : centre(box);
      out.push({ id: `${node.id}:badge`, kind: 'badge', x: cx, y: cy, z: box.z + box.h, dx: onTop ? -16 : 0, dy: onTop ? -4 : -18, opacity: 1, text: String(node.badge), tone: node.badgeTone ?? 'active' });
    }
    if (node.caption) {
      out.push({ id: `${node.id}:caption`, kind: 'chip', x: box.x + box.w, y: box.y + box.d, z: box.z, dx: 0, dy: 20, opacity: 1, text: node.caption, tone: 'plain' });
    }
  }

  const edgeLines = new Map();
  for (const edge of scene.edges ?? []) {
    const a = boxes.get(edge.from);
    const b = boxes.get(edge.to);
    if (!a || !b) continue;
    let line;
    if (edge.stem) {
      // Vertical link between stacked boxes: from the top centre of `from` to the bottom centre of `to`.
      const [ax, ay] = centre(a);
      const [bx, by] = centre(b);
      line = { x: ax, y: ay, z: a.z + a.h, x2: bx, y2: by, z2: b.z };
    } else {
      line = { ...edgeEnds(a, b, { offset: edge.offset ?? 0 }), z: 0.02, z2: 0.02 };
    }
    edgeLines.set(edge.id, line);
    out.push({
      id: edge.id, kind: edge.stem ? 'stem' : 'edge', ...line, opacity: edge.ghost ? 0.35 : 1, tone: tone(edge),
      dashed: Boolean(edge.dashed), arrow: edge.arrow !== false,
    });
    if (edge.text) {
      out.push({
        id: `${edge.id}:label`, kind: 'chip', x: line.x + (line.x2 - line.x) * (edge.labelAt ?? 0.5),
        y: line.y + (line.y2 - line.y) * (edge.labelAt ?? 0.5), z: line.z + (line.z2 - line.z) * (edge.labelAt ?? 0.5), dx: edge.labelDx ?? 0, dy: edge.labelDy ?? -14, opacity: 1, text: edge.text, tone: highlight.has(edge.id) ? 'active' : 'plain',
      });
    }
  }

  const pushToken = (token, x, y, z) => {
    const size = token.size ?? TOKEN_SIZE;
    out.push({ id: token.id, kind: 'token', x: x - size / 2, y: y - size / 2, z, w: size, d: size, h: size, opacity: token.ghost ? 0.35 : 1, tone: tone(token), hatch: hatch(token), text: token.text ?? '' });
  };

  for (const token of scene.tokens ?? []) {
    if (token.on) {
      const line = edgeLines.get(token.on);
      if (!line) continue;
      const t = token.t ?? 0.5;
      const z = line.z + (line.z2 - line.z) * t;
      pushToken(token, line.x + (line.x2 - line.x) * t, line.y + (line.y2 - line.y) * t, z);
    } else if (token.onNode) {
      const box = boxes.get(token.onNode);
      if (!box) continue;
      const [cx, cy] = centre(box);
      const slot = token.slot ?? 0;
      pushToken(token, cx + slot * 0.7, cy, box.z + box.h);
    } else if (token.at) {
      const [x, y, z = 0] = token.at;
      pushToken(token, x, y, z);
    }
  }

  for (const queue of scene.queues ?? []) {
    const [qx, qy] = queue.at;
    const step = queue.step ?? SLOT_GAP;
    const along = Array.isArray(queue.dir) ? queue.dir : queue.dir === 'y' ? [0, step] : [step, 0];
    for (let i = 0; i < queue.slots; i += 1) {
      const sx = qx + along[0] * i;
      const sy = qy + along[1] * i;
      out.push({ id: `${queue.id}:slot${i}`, kind: 'slot', x: sx - SLOT / 2, y: sy - SLOT / 2, z: 0, w: SLOT, d: SLOT, h: 0.06, opacity: 1, tone: queue.tone ?? 'idle' });
      const item = queue.items[i];
      if (item) pushToken(item, sx, sy, 0.06);
    }
    if (queue.text) {
      // Label under the middle slot.
      const middle = (queue.slots - 1) / 2;
      out.push({ id: `${queue.id}:label`, kind: 'chip', x: qx + along[0] * middle, y: qy + along[1] * middle, z: 0, dx: 0, dy: queue.labelDy ?? 30, opacity: 1, text: queue.text, tone: 'plain' });
    }
  }

  for (const chip of scene.chips ?? []) {
    let point = chip.at;
    if (chip.anchor) {
      const box = boxes.get(chip.anchor);
      if (!box) continue;
      const [cx, cy] = centre(box);
      point = [cx, cy, box.z + box.h];
    }
    const [x, y, z = 0] = point;
    out.push({ id: chip.id, kind: 'chip', x, y, z, dx: chip.dx ?? 0, dy: chip.dy ?? -16, opacity: 1, text: chip.text, tone: chip.tone ?? 'plain', leader: Boolean(chip.leader) });
  }
  return out;
}

/**
 * Drawables between two lists at t (0..1). Items in both: numbers interpolate, styles come from `to`.
 * Items only in `to` fade in; items only in `from` fade out and are dropped at t = 1.
 */
export function lerpDrawables(from, to, t) {
  if (t >= 1) return to;
  const before = new Map(from.map((item) => [item.id, item]));
  const result = [];
  const seen = new Set();
  for (const item of to) {
    seen.add(item.id);
    const old = before.get(item.id);
    if (!old || old.kind !== item.kind) {
      result.push({ ...item, opacity: (item.opacity ?? 1) * t });
      continue;
    }
    const mixed = { ...item };
    for (const key of NUMERIC) {
      if (typeof item[key] === 'number' && typeof old[key] === 'number') mixed[key] = old[key] + (item[key] - old[key]) * t;
    }
    result.push(mixed);
  }
  for (const item of from) {
    if (!seen.has(item.id)) result.push({ ...item, opacity: (item.opacity ?? 1) * (1 - t) });
  }
  return result;
}
