import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { Cutaway, isCut, sectionPlane } from '../src/cutaway.js';

describe('cutaway', () => {
  it('default plane cuts away the +z half', () => {
    const plane = sectionPlane();
    expect(isCut(plane, [0, 0, 5])).toBe(true);
    expect(isCut(plane, [0, 0, -5])).toBe(false);
    expect(isCut(sectionPlane([1, 0, 0], -10), [5, 0, 0])).toBe(true);
  });

  it('enable clips meshes and adds caps; disable restores everything', () => {
    const group = new THREE.Group();
    const material = new THREE.MeshStandardMaterial();
    const solid = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), material);
    const glass = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshStandardMaterial({ transparent: true }));
    group.add(solid, glass);
    const renderer = { localClippingEnabled: false };
    const cutaway = new Cutaway(renderer, { targets: [group] });
    cutaway.enable(true);
    expect(renderer.localClippingEnabled).toBe(true);
    expect(solid.material).not.toBe(material);
    expect(solid.material.clippingPlanes).toEqual([cutaway.plane]);
    expect(solid.children.filter((child) => child.userData.cap)).toHaveLength(1);
    expect(glass.children.filter((child) => child.userData.cap)).toHaveLength(0);
    cutaway.enable(false);
    expect(solid.material).toBe(material);
    expect(solid.children).toHaveLength(0);
  });

  it('reapply keeps a material another module set while the cut was on', () => {
    const group = new THREE.Group();
    const solid = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshStandardMaterial());
    group.add(solid);
    const cutaway = new Cutaway(null, { targets: [group] });
    cutaway.enable(true);
    const swapped = new THREE.MeshLambertMaterial();
    solid.material = swapped; // e.g. render mode switched to line
    cutaway.reapply();
    expect(solid.material.clippingPlanes).toEqual([cutaway.plane]);
    expect(solid.children.filter((child) => child.userData.cap)).toHaveLength(1);
    cutaway.enable(false);
    expect(solid.material).toBe(swapped);
  });
});
