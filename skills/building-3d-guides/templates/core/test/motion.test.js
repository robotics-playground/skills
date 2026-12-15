import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { Assembly } from '../src/assembly.js';
import { Exploder, layerVectors, radialVector } from '../src/explode.js';
import { clearOffsets, easeInOut, easeOutBack, setOffset } from '../src/motion.js';

describe('explode vectors', () => {
  it('points away from the centre with the given length, plus lift', () => {
    const [x, y, z] = radialVector([10, 5, 0], [0, 0, 0], { distance: 20, lift: 4 });
    expect([x, y, z]).toEqual([20, 4, 0]);
    const diagonal = radialVector([3, 0, 4], [0, 0, 0], { distance: 10 });
    expect(Math.hypot(...diagonal)).toBeCloseTo(10);
    expect(diagonal[0] / diagonal[2]).toBeCloseTo(3 / 4);
  });

  it('only lifts a part at the centre', () => {
    expect(radialVector([1, 2, 3], [1, 0, 3], { distance: 20, lift: 6 })).toEqual([0, 6, 0]);
  });

  it('can use the vertical offset too (flat: false)', () => {
    expect(radialVector([0, 10, 0], [0, 0, 0], { distance: 5, flat: false })).toEqual([0, 5, 0]);
  });

  it('stacks layers along an axis', () => {
    expect(layerVectors(3, 8)).toEqual([[0, 8, 0], [0, 16, 0], [0, 24, 0]]);
  });
});

describe('offsets', () => {
  it('adds named offsets to the base position and removes them', () => {
    const object = new THREE.Object3D();
    object.position.set(1, 2, 3);
    setOffset(object, 'explode', [0, 10, 0]);
    setOffset(object, 'assembly', new THREE.Vector3(5, 0, 0));
    expect(object.position.toArray()).toEqual([6, 12, 3]);
    setOffset(object, 'explode', null);
    expect(object.position.toArray()).toEqual([6, 2, 3]);
    clearOffsets(object);
    expect(object.position.toArray()).toEqual([1, 2, 3]);
  });

  it('eases from 0 to 1', () => {
    expect(easeInOut(0)).toBe(0);
    expect(easeInOut(1)).toBe(1);
    expect(easeOutBack(1)).toBeCloseTo(1);
    expect(Math.max(...[0.6, 0.7, 0.8, 0.9].map((t) => easeOutBack(t)))).toBeGreaterThan(1); // overshoot = settle
  });
});

describe('Exploder', () => {
  it('animates registered parts to their vector and back', () => {
    const part = new THREE.Object3D();
    const exploder = new Exploder({ duration: 0.5 }).add(part, [0, 10, 0]);
    let last = null;
    exploder.onChange((on) => { last = on; });
    expect(exploder.toggle()).toBe(true);
    expect(last).toBe(true);
    exploder.update(0.25);
    expect(part.position.y).toBeGreaterThan(0);
    expect(part.position.y).toBeLessThan(10);
    exploder.update(1);
    expect(part.position.y).toBeCloseTo(10);
    exploder.set(false, { instant: true });
    expect(part.position.y).toBe(0);
  });
});

describe('Assembly', () => {
  it('hides later steps, flies the active step in and keeps earlier steps built', () => {
    const [a, b, c] = [new THREE.Object3D(), new THREE.Object3D(), new THREE.Object3D()];
    const assembly = new Assembly([[a], [b], [c]], { lift: 30 });
    assembly.apply(1, 0);
    expect([a.visible, b.visible, c.visible]).toEqual([true, true, false]);
    expect(a.position.y).toBe(0);
    expect(b.position.y).toBeCloseTo(30);
    assembly.apply(1, 1);
    expect(b.position.y).toBeCloseTo(0);
    assembly.reset();
    expect(c.visible).toBe(true);
  });
});
