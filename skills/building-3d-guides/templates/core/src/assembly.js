import * as THREE from 'three';
import { clamp01, easeOutBack, setOffset } from './motion.js';
import { stepPhase } from './playback.js';

/**
 * Builds a scene step by step: the objects of each step fly in from above and settle; earlier steps
 * stay built; later steps are hidden. Drive it from a Playback: `assembly.apply(playback.index, playback.progress)`.
 */
export class Assembly {
  /**
   * steps: one array of Object3D per step (an empty array is a step with nothing to place, e.g. a check).
   * options: { lift: fly-in height in parent units, from: optional [x, y, z] direction instead of straight down }.
   */
  constructor(steps, { lift = 30, from = [0, 1, 0] } = {}) {
    this.steps = steps;
    this.direction = new THREE.Vector3(...from).normalize().multiplyScalar(lift);
  }

  /** Show steps before `index` built, step `index` at `progress` 0..1, hide later steps. */
  apply(index, progress) {
    this.steps.forEach((objects, stepIndex) => {
      const { state, t } = stepPhase(stepIndex, index, progress);
      for (const object of objects) {
        object.visible = state !== 'pending';
        const remaining = state === 'active' ? 1 - easeOutBack(clamp01(t * 1.15)) : 0;
        setOffset(object, 'assembly', this.direction.clone().multiplyScalar(remaining));
      }
    });
  }

  /** Everything built and visible (thumbnails, leaving the lesson). */
  reset() {
    for (const objects of this.steps) {
      for (const object of objects) {
        object.visible = true;
        setOffset(object, 'assembly', null);
      }
    }
  }
}
