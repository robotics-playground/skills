import * as THREE from 'three';
import { textTexture } from '@core/geometry.js';
import { INK } from '@core/materials.js';

// Drafting dimensions drawn in 3D: extension lines, a dimension line with filled arrowheads and a text label
// that always faces the camera. All in one group with render role 'keep' (same in every render mode).

const MONO = '"JetBrains Mono", ui-monospace, monospace';

function lineMaterial(color, opacity = 1, dashed = false) {
  const options = { color, transparent: opacity < 1, opacity, depthTest: true, toneMapped: false };
  return dashed ? new THREE.LineDashedMaterial({ ...options, dashSize: 6, gapSize: 4 }) : new THREE.LineBasicMaterial(options);
}

function segment(points, material) {
  const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), material);
  if (material.isLineDashedMaterial) line.computeLineDistances();
  line.raycast = () => {};
  return line;
}

/** Text label sprite, `height` mm tall, paper box behind the text so it breaks the line like on a drawing. */
export function textSprite(text, { height = 8, color = '#1d2433', paper = 'rgba(242,236,220,0.92)', weight = 600 } = {}) {
  const font = `${weight} 64px ${MONO}`;
  const probe = document.createElement('canvas').getContext('2d');
  probe.font = font;
  const width = Math.ceil(probe.measureText(text).width) + 36;
  const texture = textTexture((context, w, h) => {
    context.fillStyle = paper;
    context.fillRect(0, 0, w, h);
    context.fillStyle = color;
    context.font = font;
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.fillText(text, w / 2, h / 2 + 3);
  }, width, 88);
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, depthTest: false, toneMapped: false, transparent: true }));
  sprite.scale.set((height * width) / 88, height, 1);
  sprite.renderOrder = 20;
  sprite.raycast = () => {};
  return sprite;
}

function arrowhead(at, direction, size, material) {
  const cone = new THREE.Mesh(new THREE.ConeGeometry(size * 0.28, size, 10), material);
  cone.position.copy(at).addScaledVector(direction, -size / 2);
  cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction);
  cone.raycast = () => {};
  return cone;
}

/**
 * Linear dimension between two points. `label` = textSprite options for the text (theme ink and paper). `offset` (Vector3) moves the dimension line away from the part;
 * extension lines run from the points to the dimension line (+2 mm overshoot). Returns a Group.
 */
export function linearDimension(from, to, offset, text, { color = INK, arrow = 7, textHeight = 10, label: labelStyle = {} } = {}) {
  const group = new THREE.Group();
  const lines = lineMaterial(color, 0.85);
  const solid = new THREE.MeshBasicMaterial({ color, toneMapped: false });
  const a = from.clone().add(offset);
  const b = to.clone().add(offset);
  const out = offset.clone().normalize();
  group.add(segment([from.clone().addScaledVector(out, 2), a.clone().addScaledVector(out, 3)], lines));
  group.add(segment([to.clone().addScaledVector(out, 2), b.clone().addScaledVector(out, 3)], lines));
  group.add(segment([a, b], lines));
  const along = b.clone().sub(a).normalize();
  group.add(arrowhead(b, along, arrow, solid), arrowhead(a, along.clone().negate(), arrow, solid));
  const label = textSprite(text, { height: textHeight, ...labelStyle });
  label.position.copy(a).add(b).multiplyScalar(0.5);
  group.add(label);
  return group;
}

/** Dashed circle on a horizontal plane (y) around center: reach envelope, swept area. */
export function ringOutline(center, radius, y, { color = 0xe2662a, opacity = 0.9, dashed = true, segments = 128 } = {}) {
  const points = [];
  for (let index = 0; index <= segments; index += 1) {
    const angle = (index / segments) * Math.PI * 2;
    points.push(new THREE.Vector3(center.x + Math.cos(angle) * radius, y, center.z + Math.sin(angle) * radius));
  }
  return segment(points, lineMaterial(color, opacity, dashed));
}

/** Radius dimension: line from center to the circle at `angle` (radians, from +x toward +z), one arrow, text. */
export function radiusDimension(center, radius, angle, y, text, { color = INK, arrow = 7, textHeight = 10, label: labelStyle = {} } = {}) {
  const group = new THREE.Group();
  const direction = new THREE.Vector3(Math.cos(angle), 0, Math.sin(angle));
  const start = new THREE.Vector3(center.x, y, center.z);
  const end = start.clone().addScaledVector(direction, radius);
  group.add(segment([start, end], lineMaterial(color, 0.85)));
  group.add(arrowhead(end, direction, arrow, new THREE.MeshBasicMaterial({ color, toneMapped: false })));
  const label = textSprite(text, { height: textHeight, ...labelStyle });
  label.position.copy(start).addScaledVector(direction, radius * 0.62);
  label.position.y += 6;
  group.add(label);
  return group;
}

/** Angle arc between two directions in a plane, with text. Used for the joint-limit sweep. */
export function arcLine(center, radius, from, to, axis = 'z', { color = INK, opacity = 0.6 } = {}) {
  const points = [];
  const steps = 48;
  for (let index = 0; index <= steps; index += 1) {
    const angle = from + ((to - from) * index) / steps;
    const point = axis === 'z'
      ? new THREE.Vector3(Math.cos(angle) * radius, Math.sin(angle) * radius, 0)
      : new THREE.Vector3(Math.cos(angle) * radius, 0, -Math.sin(angle) * radius);
    points.push(point.add(center));
  }
  return segment(points, lineMaterial(color, opacity, true));
}
