import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { parseCsv } from '../src/csv.js';
import { ghostColor, material, physical, setLook, toon } from '../src/materials.js';
import { AdaptiveQuality, lowQualityRequested } from '../src/quality.js';
import { screenRect } from '../src/selection.js';
import { SimulationBase, slider, toggle, validateSimulation } from '../src/simulation.js';
import { fitDistance, fitZoom } from '../src/stage.js';
import { part, pinWorld, findAncestor } from '../src/part.js';

describe('parseCsv', () => {
  it('reads quoted fields with commas and escaped quotes', () => {
    expect(parseCsv('﻿a,b,c\r\n1,"x, y","say ""hi"""\r\n')).toEqual([{ a: '1', b: 'x, y', c: 'say "hi"' }]);
  });
  it('keeps empty fields', () => {
    expect(parseCsv('a,b\n,2\n')).toEqual([{ a: '', b: '2' }]);
  });
});

describe('materials', () => {
  it('ghost colour is lighter and greyer', () => {
    const ghost = ghostColor(0xff0000);
    const [r, g, b] = [(ghost >> 16) & 255, (ghost >> 8) & 255, ghost & 255];
    expect(r - g).toBeLessThan(80);
    expect(g).toBeGreaterThan(100);
    expect(b).toBe(g);
  });

  it('look switch picks toon or physical, cached per colour', () => {
    setLook('toon');
    expect(material(0x123456)).toBe(toon(0x123456));
    setLook('physical');
    const metal = material(0x123456, { kind: 'metal' });
    expect(metal.isMeshPhysicalMaterial).toBe(true);
    expect(metal.metalness).toBeGreaterThan(0.5);
    expect(metal).toBe(physical('metal', 0x123456));
    expect(material(0x123456, { kind: 'acrylic' }).transparent).toBe(true);
    setLook('toon');
    expect(() => setLook('clay')).toThrow();
  });
});

describe('quality', () => {
  it('lowers the pixel ratio after a run of slow frames and raises it after fast ones', () => {
    const quality = new AdaptiveQuality({ max: 2, min: 0.5, slowFrames: 3, fastFrames: 4 });
    expect([60, 60].map((ms) => quality.sample(ms))).toEqual([null, null]);
    expect(quality.sample(60)).toBe(1.5);
    expect(quality.sample(2000)).toBeNull(); // hidden-tab gap ignored
    for (let frame = 0; frame < 3; frame += 1) quality.sample(10);
    expect(quality.sample(10)).toBe(2);
  });

  it('never goes below the minimum', () => {
    const quality = new AdaptiveQuality({ max: 1, min: 0.5, slowFrames: 1 });
    for (let frame = 0; frame < 20; frame += 1) quality.sample(100);
    expect(quality.ratio).toBe(0.5);
  });

  it('reads ?low=1 first, then storage', () => {
    expect(lowQualityRequested('?low=1', null)).toBe(true);
    expect(lowQualityRequested('?low=0', { getItem: () => '1' })).toBe(false);
    expect(lowQualityRequested('', { getItem: () => '1' })).toBe(true);
    expect(lowQualityRequested('', { getItem: () => { throw new Error('blocked'); } })).toBe(false);
  });
});

describe('selection geometry', () => {
  it('screen rectangle around projected points', () => {
    expect(screenRect([{ x: 10, y: 40 }, { x: 30, y: 5 }, { x: 20, y: 20 }])).toEqual({ left: 10, top: 5, right: 30, bottom: 40, width: 20, height: 35 });
  });
});

describe('camera fit', () => {
  it('orthographic zoom fits the smaller side', () => {
    expect(fitZoom(50, 800, 400)).toBe(4);
  });
  it('perspective distance grows when the view is narrow', () => {
    const wide = fitDistance(10, 35, 2);
    const narrow = fitDistance(10, 35, 0.5);
    expect(narrow).toBeGreaterThan(wide);
    expect(wide).toBeCloseTo(10 / Math.sin(THREE.MathUtils.degToRad(17.5)));
  });
});

describe('simulation interface', () => {
  it('accepts a complete simulation', () => {
    class Demo extends SimulationBase {
      constructor() {
        super();
        let value = 1;
        let on = false;
        this.controls = [slider({ id: 'v', label: 'V', get: () => value, set: (next) => { value = next; } })];
        this.toggles = [toggle({ id: 't', label: 'T', get: () => on, set: (next) => { on = next; } })];
        this.readouts = { status: ['STATUS', () => this.status()] };
        this.graph = { minimum: 0, maximum: 1, line: () => 0, bar: () => 0, levels: [], unit: '', barLabel: '' };
      }
    }
    const demo = new Demo();
    expect(validateSimulation(demo)).toEqual([]);
    const lines = [];
    demo.onEvent((text, kind) => lines.push(kind));
    demo.start();
    demo.stop();
    expect(lines).toEqual(['info', 'warn']);
  });

  it('lists what is missing', () => {
    const problems = validateSimulation({ state: {}, controls: [{ id: 'a', min: 1, max: 0 }], readouts: { x: 'bad' } });
    expect(problems).toContain('state.running is missing');
    expect(problems).toContain('control a: get() is missing');
    expect(problems).toContain('control a: min must be below max');
    expect(problems).toContain('readout x must be [LABEL, (state) => text]');
  });
});

describe('part helpers', () => {
  it('pinWorld follows the placed part; findAncestor finds the labelled group', () => {
    const resistor = part('R1 · 470 Ω', { a: new THREE.Vector3(-5, 0, 0) }, { ref: 'R1' });
    resistor.position.set(10, 0, 0);
    const body = new THREE.Mesh();
    resistor.add(body);
    expect(pinWorld(resistor, 'a').toArray()).toEqual([5, 0, 0]);
    expect(() => pinWorld(resistor, 'z')).toThrow();
    expect(findAncestor(body)).toBe(resistor);
    expect(findAncestor(body, (object) => object.userData.ref === 'R1').userData.ref).toBe('R1');
  });
});
