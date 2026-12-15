import * as THREE from 'three';
import { Exploder } from './explode.js';
import { topOf } from './part.js';
import { signalDots, wire } from './wires.js';

/**
 * Collects objects, named anchors, step groups, explode vectors and per-frame updates for one scene.
 * Shells extend it (the lesson shell adds boards). `build()` returns the scene content object for Stage.
 */
export class SceneBuilder {
  constructor() {
    this.root = new THREE.Group();
    this.anchorTable = {};
    this.updates = [];
    this.groups = new Map(); // step / isolate key -> [Object3D]
    this.exploder = new Exploder();
  }

  /** Add an object to the root at `position`, turned by `rotationY` radians. Returns the object. */
  add(object, position = [0, 0, 0], rotationY = 0) {
    object.position.set(...position);
    object.rotation.y = rotationY;
    this.root.add(object);
    this.root.updateMatrixWorld(true);
    return object;
  }

  /** Callout leaders and labels end on anchors: `resolve()` returns a world point, read every frame. */
  anchor(name, resolve) {
    this.anchorTable[name] = resolve;
  }

  /** Anchor at the top centre of an object's bounding box. */
  anchorTop(name, object) {
    this.anchor(name, () => topOf(object));
  }

  /**
   * Name a set of objects with a key (BOM ref, step key, sub-system name). Lesson steps, isolate-on-hover and
   * part cards look objects up by these keys. Adding to an existing key appends.
   */
  group(key, ...objects) {
    if (!this.groups.has(key)) this.groups.set(key, []);
    this.groups.get(key).push(...objects.flat().filter(Boolean));
  }

  /** Register an object for the exploded view: it moves by `vector` (parent-local [x, y, z]). */
  explode(object, vector) {
    this.exploder.add(object, vector);
  }

  /** Per-frame update: `update(seconds, state)`, state = simulation state (or {}). */
  onUpdate(update) {
    this.updates.push(update);
  }

  /** Signal dots along a curve in root coordinates; `speed(state)` sets the speed, 0 hides them. */
  dots(curve, color, speed, count = 4) {
    const runner = signalDots(curve, color, count);
    this.root.add(runner.group);
    this.updates.push((seconds, state) => runner.update(seconds, speed(state)));
    return runner;
  }

  /** Tube through world points, added to the root. */
  wire(points, color, radius, cornerRadius, options) {
    const tube = wire(points, color, radius, cornerRadius, options);
    this.root.add(tube);
    return tube;
  }

  /**
   * Scene content: { root, view, anchor(name), objects(key), keys(), exploder, animate(seconds), ...extra }.
   * `simulation` may be null (state {}).
   */
  build(simulation, view, extra = {}) {
    this.root.updateMatrixWorld(true);
    const { groups, exploder, updates, anchorTable } = this;
    return {
      root: this.root,
      view,
      exploder,
      anchor: (name) => {
        const resolve = anchorTable[name];
        if (!resolve) throw new Error(`Scene has no anchor "${name}"`);
        return resolve();
      },
      hasAnchor: (name) => name in anchorTable,
      objects: (key) => groups.get(key) ?? [],
      keys: () => [...groups.keys()],
      animate: (seconds) => {
        exploder.update(seconds);
        const state = simulation?.state ?? {};
        for (const update of updates) update(seconds, state);
      },
      ...extra,
    };
  }
}
