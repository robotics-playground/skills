import * as THREE from 'three';

// Several features move the same object (explode, step fly-in, user drag). Each writes a named offset;
// the object's position is always its base position plus the sum of its offsets, so they never fight.

/** Ease in and out (cubic), t in 0..1. */
export const easeInOut = (t) => (t < 0.5 ? 4 * t * t * t : 1 - (-2 * t + 2) ** 3 / 2);

/** Ease out with a small overshoot ("settle"), t in 0..1. */
export const easeOutBack = (t, overshoot = 1.4) => 1 + (overshoot + 1) * (t - 1) ** 3 + overshoot * (t - 1) ** 2;

/** Clamp to 0..1. */
export const clamp01 = (value) => Math.min(1, Math.max(0, value));

/** Set offset `key` of an object (parent-local units). The first call stores the current position as base. */
export function setOffset(object, key, offset) {
  const data = object.userData;
  if (!data.basePosition) data.basePosition = object.position.clone();
  data.offsets ??= {};
  if (!offset || (offset.x === 0 && offset.y === 0 && offset.z === 0)) delete data.offsets[key];
  else data.offsets[key] = offset.clone ? offset.clone() : new THREE.Vector3(...offset);
  object.position.copy(data.basePosition);
  for (const value of Object.values(data.offsets)) object.position.add(value);
}

/** Remove every offset and put the object back at its base position. */
export function clearOffsets(object) {
  if (!object.userData.basePosition) return;
  object.userData.offsets = {};
  object.position.copy(object.userData.basePosition);
}
