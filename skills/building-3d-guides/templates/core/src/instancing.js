import * as THREE from 'three';

// InstancedMesh from a list of placements, for repeated items nobody clicks on their own (trees, bolts, rollers,
// totes in a rack, lane marks). Keep clickable items as normal meshes; put an instanced mesh inside a clickable
// group when the group as a whole is the thing to select.

const matrix = new THREE.Matrix4();
const rotation = new THREE.Quaternion();
const up = new THREE.Vector3(0, 1, 0);
const position = new THREE.Vector3();
const scale = new THREE.Vector3();
const color = new THREE.Color();

/**
 * Matrix of one placement `{ position: [x, y, z], rotationY?, rotation?: [x, y, z], scale?: number | [x, y, z] }`.
 * Writes into `target` (default: a shared matrix) and returns it.
 */
export function placementMatrix(placement, target = matrix) {
  position.set(...placement.position);
  if (placement.rotation) rotation.setFromEuler(new THREE.Euler(...placement.rotation));
  else rotation.setFromAxisAngle(up, placement.rotationY ?? 0);
  const s = placement.scale ?? 1;
  if (Array.isArray(s)) scale.set(...s); else scale.setScalar(s);
  return target.compose(position, rotation, scale);
}

/**
 * InstancedMesh with one instance per placement. options: `{ shadows = true, pickable = false, colors }` where
 * `colors` is a list of hex colours (or placement.color is used). Not pickable by default (raycast off).
 * The full count is kept in `userData.fullCount` for setDensity.
 */
export function instanced(geometry, material, placements, { shadows = true, pickable = false, colors } = {}) {
  const result = new THREE.InstancedMesh(geometry, material, Math.max(1, placements.length));
  placements.forEach((placement, index) => {
    result.setMatrixAt(index, placementMatrix(placement));
    const hex = colors?.[index] ?? placement.color;
    if (hex !== undefined) result.setColorAt(index, color.set(hex));
  });
  result.count = placements.length;
  result.userData.fullCount = placements.length;
  result.castShadow = shadows;
  result.receiveShadow = true;
  if (!pickable) result.raycast = () => {};
  result.instanceMatrix.needsUpdate = true;
  if (result.instanceColor) result.instanceColor.needsUpdate = true;
  result.computeBoundingSphere();
  result.computeBoundingBox();
  return result;
}

/**
 * Show only the first `fraction` (0..1) of the instances, e.g. fewer trees in low quality.
 * Order placements so the most important ones come first.
 */
export function setDensity(mesh, fraction) {
  const full = mesh.userData.fullCount ?? mesh.count;
  mesh.count = Math.max(0, Math.min(full, Math.round(full * fraction)));
}

/** Show `count` instances (≤ the full count), e.g. totes on a shelf that follow the stock level. */
export function setVisibleCount(mesh, count) {
  mesh.count = Math.max(0, Math.min(mesh.userData.fullCount ?? count, count));
}
