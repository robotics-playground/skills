import * as THREE from 'three';
import { beforeAll, describe, expect, it } from 'vitest';
import { setLook } from '@core/materials.js';
import { PARTS, SERVO } from '../src/data/servo.js';

let model;
beforeAll(async () => {
  setLook('physical');
  const { buildServo } = await import('../src/three/servoModel.js');
  model = buildServo();
});

describe('servo model (detail standard)', () => {
  it('lists at least 30 named parts, each with a name, role, spec and source', () => {
    const entries = Object.entries(PARTS);
    expect(entries.length).toBeGreaterThanOrEqual(30);
    for (const [ref, entry] of entries) {
      for (const field of ['name', 'role', 'spec', 'material', 'source']) expect(entry[field], `${ref}.${field}`).toBeTruthy();
    }
  });

  it('builds one or more labelled objects for every part in the list', () => {
    for (const ref of Object.keys(PARTS)) {
      const objects = model.refs.get(ref) ?? [];
      expect(objects.length, ref).toBeGreaterThan(0);
      for (const object of objects) {
        expect(object.userData.label).toBeTruthy();
        expect(object.userData.ref).toBe(ref);
      }
    }
    let labelled = 0;
    model.root.traverse((object) => { if (object.userData.label) labelled += 1; });
    expect(labelled).toBeGreaterThanOrEqual(45); // instances: 4 grommets, 4 eyelets, 4 screws, 2 magnets, ...
  });

  it('uses at least four physical material types', () => {
    const kinds = new Set();
    model.root.traverse((object) => {
      if (!object.isMesh || !object.material.isMeshPhysicalMaterial) return;
      const m = object.material;
      kinds.add(m.metalness > 0.5 ? 'metal' : m.sheen > 0 ? 'rubber' : m.clearcoat > 0.5 ? 'pcb' : 'plastic');
    });
    expect(kinds.size).toBeGreaterThanOrEqual(4);
  });

  it('matches the datasheet size: case 40.4 × 19.8 mm, tabs 54.4 mm', () => {
    const box = new THREE.Box3().setFromObject(model.refs.get('caseMiddle')[0]);
    const size = box.getSize(new THREE.Vector3());
    expect(size.x).toBeCloseTo(SERVO.tabs.length.value, 1);
    expect(size.z).toBeCloseTo(SERVO.body.width.value, 1);
    const all = new THREE.Box3();
    for (const ref of ['caseTop', 'caseMiddle', 'caseBottom']) all.union(new THREE.Box3().setFromObject(model.refs.get(ref)[0]));
    const body = all.getSize(new THREE.Vector3());
    expect(body.y).toBeGreaterThan(SERVO.body.height.value - 0.5); // boss included: a little taller
    expect(body.y).toBeLessThan(SERVO.body.height.value + 3);
  });

  it('registers explode channels and cut targets', () => {
    expect(model.channels.lid.length).toBeGreaterThan(3);
    expect(model.channels.gears).toHaveLength(4);
    expect(model.channels.base.length).toBeGreaterThan(2);
    expect(model.cutTargets.length).toBeGreaterThan(10);
  });
});
