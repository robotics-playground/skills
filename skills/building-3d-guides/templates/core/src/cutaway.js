import * as THREE from 'three';
import { INK, noOutline } from './materials.js';
import { addHatch } from './renderModes.js';

// Section view: one clipping plane through chosen objects, with capped (filled, hatched) cut faces.
// Caps use the back-face trick: each clipped mesh gets a twin that draws only its back faces in the cap colour.
// Looking into the cut you see the inside of the solid, so the cut face reads as a filled section. No stencil
// buffer needed (core Stage renders without one). Works for closed meshes; open shells show their inside.

/**
 * Plane that keeps the side where normal · p + offset >= 0 and cuts away the rest. Pure.
 * Default: cut away everything in front of z = 0 (the +z half).
 */
export function sectionPlane(normal = [0, 0, -1], offset = 0) {
  return new THREE.Plane(new THREE.Vector3(...normal).normalize(), offset);
}

/** True when the plane cuts this point away. Pure. */
export function isCut(plane, point) {
  const p = Array.isArray(point) ? new THREE.Vector3(...point) : point;
  return plane.distanceToPoint(p) < 0;
}

function cloneWithPlane(source, planes) {
  const copy = source.clone();
  // clone() does not carry shader patches; keep them (render-mode hatching).
  copy.onBeforeCompile = source.onBeforeCompile;
  copy.customProgramCacheKey = source.customProgramCacheKey;
  copy.userData = { ...source.userData };
  copy.clippingPlanes = planes;
  copy.clipShadows = true;
  return copy;
}

/**
 * Section view over a set of objects. `enable(true)` swaps each mesh's material for a clipped copy and adds a cap
 * twin; `enable(false)` puts everything back. Materials changed by others (render modes, isolate) must be set
 * before `enable(true)`; call `reapply()` after such a change while the section is on.
 */
export class Cutaway {
  constructor(renderer, { plane = sectionPlane(), capColor = 0xd8cdb2, hatchColor = INK, targets = [] } = {}) {
    this.renderer = renderer;
    this.plane = plane;
    this.planes = [plane];
    this.targets = targets;
    this.enabled = false;
    this.saved = new Map(); // object -> original material
    this.caps = [];
    this.clones = new WeakMap(); // source material -> clipped copy
    this.sources = new WeakMap(); // clipped copy -> source material
    this.capMaterial = noOutline(addHatch(new THREE.MeshBasicMaterial({ color: capColor, side: THREE.BackSide }), {
      ink: hatchColor, color: capColor, levels: [2, 2], spacing: 5, width: 1, strength: 0.55, flat: false,
    }));
    this.capMaterial.clippingPlanes = this.planes;
    this.capMaterial.toneMapped = false;
  }

  /** Objects (groups) to cut. */
  setTargets(objects) {
    const on = this.enabled;
    this.enable(false);
    this.targets = objects;
    this.enable(on);
  }

  clipped(material) {
    if (!this.clones.has(material)) {
      const copy = cloneWithPlane(material, this.planes);
      this.clones.set(material, copy);
      this.sources.set(copy, material);
    }
    return this.clones.get(material);
  }

  /** Turn the section on or off. */
  enable(on) {
    if (on === this.enabled) return;
    this.enabled = on;
    if (on) this.attach(); else this.detach();
  }

  attach() {
    if (this.renderer) this.renderer.localClippingEnabled = true;
    const meshes = [];
    for (const target of this.targets) {
      target.traverse((object) => {
        if ((object.isMesh || object.isLineSegments) && !object.userData.cap && object.material && !Array.isArray(object.material)) meshes.push(object);
      });
    }
    for (const object of meshes) {
      const own = this.sources.get(object.material) ?? object.material;
      this.saved.set(object, own);
      object.material = this.clipped(own);
      if (object.isMesh && !object.material.transparent && !object.userData.noCap) {
        const cap = new THREE.Mesh(object.geometry, this.capMaterial);
        cap.userData.cap = true;
        cap.raycast = () => {};
        cap.castShadow = false;
        object.add(cap);
        this.caps.push(cap);
      }
    }
  }

  detach() {
    for (const [object, material] of this.saved) object.material = material;
    this.saved.clear();
    for (const cap of this.caps) cap.removeFromParent();
    this.caps = [];
  }

  /** Re-clip after another module swapped materials while the section is on (their new materials are kept). */
  reapply() {
    if (!this.enabled) return;
    for (const cap of this.caps) cap.removeFromParent();
    this.caps = [];
    this.saved.clear();
    this.attach();
  }
}
