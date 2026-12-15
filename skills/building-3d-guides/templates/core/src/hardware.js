import * as THREE from 'three';
import { box, cylinder } from './geometry.js';
import { part } from './part.js';

// Fasteners in mm, so every hero object can show its screws, nuts and standoffs (detail-standard.md).

/** Metric sizes. Head: ISO 7045 pan head; nut: ISO 4032 (datasheet). Standoff hex: brass standoff (listing). */
export const METRIC = {
  M2: { diameter: 2, headDiameter: 4.0, headHeight: 1.6, nutWidth: 4.0, nutHeight: 1.6, standoffHex: 3.5 },
  M2_5: { diameter: 2.5, headDiameter: 5.0, headHeight: 2.0, nutWidth: 5.0, nutHeight: 2.0, standoffHex: 4.5 },
  M3: { diameter: 3, headDiameter: 5.6, headHeight: 2.4, nutWidth: 5.5, nutHeight: 2.4, standoffHex: 5.0 },
};

const STEEL = 0xb9bec6;
const BRASS = 0xc9a447;

function size(name) {
  const entry = METRIC[name];
  if (!entry) throw new Error(`Unknown metric size ${name}`);
  return entry;
}

/** Pan head screw with a cross recess, head on top. Bottom of the head at y = 0, shank goes down by `length`. */
export function panScrew(label, { size: name = 'M2', length = 5, color = STEEL } = {}) {
  const { diameter, headDiameter, headHeight } = size(name);
  const group = part(label, { tip: new THREE.Vector3(0, -length, 0) });
  const head = cylinder(headDiameter / 2 * 0.92, headDiameter / 2, headHeight, color, 24, { kind: 'metal' });
  head.position.y = headHeight / 2;
  const crossA = box(headDiameter * 0.55, 0.25, headDiameter * 0.14, 0x4a4f58, { edges: false, kind: 'metal' });
  crossA.position.y = headHeight + 0.01;
  const crossB = crossA.clone();
  crossB.rotation.y = Math.PI / 2;
  const shank = cylinder(diameter / 2, diameter / 2, length, color, 12, { edges: false, kind: 'metal' });
  shank.position.y = -length / 2;
  group.add(head, crossA, crossB, shank);
  return group;
}

/** Hex standoff (female-female), top at y = 0, `length` down. */
export function standoff(label, { size: name = 'M2', length = 10, color = BRASS } = {}) {
  const { standoffHex } = size(name);
  const group = part(label, { bottom: new THREE.Vector3(0, -length, 0) });
  // Hexagon across flats = standoffHex: circumradius = AF / sqrt(3).
  const body = cylinder(standoffHex / Math.sqrt(3), standoffHex / Math.sqrt(3), length, color, 6, { kind: 'gold', threshold: 20 });
  body.position.y = -length / 2;
  group.add(body);
  return group;
}

/** Hex nut, bottom at y = 0. */
export function hexNut(label, { size: name = 'M2', color = STEEL } = {}) {
  const { nutWidth, nutHeight, diameter } = size(name);
  const group = part(label);
  const body = cylinder(nutWidth / Math.sqrt(3), nutWidth / Math.sqrt(3), nutHeight, color, 6, { kind: 'metal', threshold: 20 });
  body.position.y = nutHeight / 2;
  const hole = cylinder(diameter / 2, diameter / 2, nutHeight + 0.02, 0x2b2d33, 12, { edges: false });
  hole.position.y = nutHeight / 2;
  group.add(body, hole);
  return group;
}
