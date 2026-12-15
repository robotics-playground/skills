import * as THREE from 'three';
import { clamp01, easeInOut, setOffset } from './motion.js';

/**
 * Vector that moves a part away from `center` by `distance`, plus `lift` straight up. Pure.
 * position, center: [x, y, z] or Vector3. Returns [x, y, z]. A part at the centre only lifts.
 */
export function radialVector(position, center, { distance = 20, lift = 0, flat = true } = {}) {
  const [px, py, pz] = Array.isArray(position) ? position : [position.x, position.y, position.z];
  const [cx, cy, cz] = Array.isArray(center) ? center : [center.x, center.y, center.z];
  const dx = px - cx;
  const dy = flat ? 0 : py - cy;
  const dz = pz - cz;
  const length = Math.hypot(dx, dy, dz);
  if (length < 1e-9) return [0, lift, 0];
  return [(dx / length) * distance, (dy / length) * distance + lift, (dz / length) * distance];
}

/**
 * Lift per layer: parts listed bottom to top get `gap`, 2 x `gap`, ... along `axis`. Pure.
 * Returns one [x, y, z] per layer.
 */
export function layerVectors(count, gap = 10, axis = [0, 1, 0]) {
  return Array.from({ length: count }, (_, index) => axis.map((value) => value * gap * (index + 1)));
}

/**
 * Assembled <-> exploded toggle. Register parts with an explode vector (parent-local units);
 * `update(seconds)` animates. Works with other movers through motion.setOffset (key 'explode').
 */
export class Exploder {
  constructor({ duration = 0.6 } = {}) {
    this.duration = duration;
    this.entries = [];
    this.amount = 0; // 0 assembled .. 1 exploded
    this.target = 0;
    this.listeners = new Set();
  }

  /** Register `object` to move by `vector` ([x, y, z] or Vector3) when exploded. */
  add(object, vector) {
    this.entries.push({ object, vector: Array.isArray(vector) ? new THREE.Vector3(...vector) : vector.clone() });
    return this;
  }

  get size() { return this.entries.length; }
  get exploded() { return this.target === 1; }

  /** Explode (true) or assemble (false). `instant` skips the animation. */
  set(on, { instant = false } = {}) {
    this.target = on ? 1 : 0;
    if (instant) {
      this.amount = this.target;
      this.apply();
    }
    for (const listener of this.listeners) listener(Boolean(on));
  }

  toggle() {
    this.set(!this.exploded);
    return this.exploded;
  }

  /** listener(exploded) on every set/toggle. Returns an unsubscribe function. */
  onChange(listener) {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  /** Advance the animation. Call once per frame. */
  update(seconds) {
    if (this.amount === this.target) return;
    const step = seconds / this.duration;
    this.amount = this.target > this.amount ? Math.min(this.target, this.amount + step) : Math.max(this.target, this.amount - step);
    this.apply();
  }

  apply() {
    const t = easeInOut(clamp01(this.amount));
    for (const { object, vector } of this.entries) setOffset(object, 'explode', vector.clone().multiplyScalar(t));
  }
}
