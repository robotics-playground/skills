import { describe, expect, it } from 'vitest';
import { JOINTS } from '../src/data/product.js';
import { forward } from '../src/sim/kinematics.js';
import { applyPose, createPivots, fromThree, toThree } from '../src/three/frames.js';

describe('3D pivots follow the kinematics', () => {
  it('robot <-> three frame mapping round-trips', () => {
    expect(fromThree(toThree(1, 2, 3))).toEqual({ x: 1, y: 2, z: 3 });
  });

  it('TCP of the posed pivot chain equals forward(q) for random poses', () => {
    const pivots = createPivots();
    let seed = 3;
    const random = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
    for (let index = 0; index < 50; index += 1) {
      const q = JOINTS.map((joint) => joint.min + random() * (joint.max - joint.min));
      applyPose(pivots, q);
      pivots.yaw.updateMatrixWorld(true);
      const world = fromThree(pivots.tcp.getWorldPosition(pivots.tcp.position.clone()));
      const expected = forward(q);
      expect(world.x).toBeCloseTo(expected.x, 6);
      expect(world.y).toBeCloseTo(expected.y, 6);
      expect(world.z).toBeCloseTo(expected.z, 6);
    }
  });
});
