import * as THREE from 'three';

/**
 * Group for one named part. `label` shows on hover; `pins` is a table of local points (Vector3) such as
 * lead ends or wire exits. `meta.ref` links the part to a BOM line or catalogue entry (part card, isolate).
 */
export function part(label, pins = {}, meta = {}) {
  const group = new THREE.Group();
  group.name = meta.ref ?? label;
  group.userData.label = label;
  group.userData.pins = pins;
  if (meta.ref) group.userData.ref = meta.ref;
  return group;
}

/** World position of a named pin of a placed part. Throws when the pin does not exist. */
export function pinWorld(partGroup, name) {
  const local = partGroup.userData.pins?.[name];
  if (!local) throw new Error(`${partGroup.userData.label}: no pin ${name}`);
  partGroup.updateWorldMatrix(true, false);
  return partGroup.localToWorld(local.clone());
}

/** Point at the top centre of an object's world bounding box. */
export function topOf(object) {
  const bounds = new THREE.Box3().setFromObject(object);
  return new THREE.Vector3((bounds.min.x + bounds.max.x) / 2, bounds.max.y, (bounds.min.z + bounds.max.z) / 2);
}

/** Nearest ancestor (or the object itself) for which `test(object)` is true; default: has a hover label. */
export function findAncestor(object, test = (candidate) => Boolean(candidate.userData.label)) {
  let current = object;
  while (current && !test(current)) current = current.parent;
  return current ?? null;
}
