import { describe, expect, it } from 'vitest';
import { buildLayout, MOUNT, MOUNT_HOLES } from '../src/board/layout.js';
import { partRows, pinRows } from '../src/data/catalog.js';
import { lessons } from '../src/data/lessons.js';
import { fittedIn, GROUP_REFS, lessonSteps, partInfo } from '../src/data/parts.js';
import { resistorBands } from '../src/three/parts/components.js';
import { pinRowRefs } from '../src/ui/tables.js';

const BOM_REFS = partRows.flatMap((row) => row.Ref.split(',').map((ref) => ref.trim()));
// Scene group keys registered by src/three/lessonBuilder.js, scenes.js and machineScene.js.
const SCENE_GROUPS = ['board', 'wires', 'mounts', 'labels', 'case', 'cables', 'machine'];

describe('lesson steps', () => {
  it('every lesson has steps, and every step key is a BOM ref or a known scene group', () => {
    for (const lesson of lessons) {
      const steps = lessonSteps(lesson);
      expect(steps.length, lesson.id).toBeGreaterThan(0);
      for (const step of steps) {
        expect(step.text, lesson.id).toBeTruthy();
        for (const key of step.parts) expect([...BOM_REFS, ...SCENE_GROUPS], `${lesson.id}: ${key}`).toContain(key);
      }
    }
  });

  it('normalises plain string steps', () => {
    expect(lessonSteps({ steps: ['Do it.'] })).toEqual([{ text: 'Do it.', parts: [], seconds: 1.6 }]);
    expect(lessonSteps({})).toEqual([]);
  });
});

describe('part card data', () => {
  it('has a card for every part a lesson lists', () => {
    for (const lesson of lessons) for (const ref of lesson.parts) expect(partInfo(ref), `${lesson.id}: ${ref}`).not.toBeNull();
  });

  it('takes name and quantity from the BOM and extra specs with sources', () => {
    const info = partInfo('Q2');
    expect(info.name).toBe('2N3904 NPN TO-92');
    expect(info.qty).toBe('2');
    for (const spec of info.specs) expect(spec).toHaveLength(3);
    expect(partInfo('NOPE')).toBeNull();
  });

  it('finds the first lesson and step that fit a part, also through a group key', () => {
    expect(fittedIn('R3', lessons)).toEqual({ lessonIndex: 1, stepIndex: 1 });
    const board = lessons.findIndex((lesson) => lesson.id === 'board');
    expect(GROUP_REFS.mounts).toContain('H2');
    expect(fittedIn('H2', lessons)).toEqual({ lessonIndex: board, stepIndex: 5 });
    expect(fittedIn('NOPE', lessons)).toBeNull();
  });

  it('maps pin map rows to the connector refs they touch', () => {
    const refs = new Set(pinRows.flatMap(pinRowRefs));
    expect([...refs].sort()).toEqual(['J1', 'J2', 'J3', 'J4']);
  });
});

describe('model details', () => {
  it('resistor bands follow the 4-band colour code', () => {
    expect(resistorBands(470)).toEqual(['yellow', 'violet', 'brown', 'gold']);
    expect(resistorBands(10000)).toEqual(['brown', 'black', 'orange', 'gold']);
    expect(resistorBands(47)).toEqual(['yellow', 'violet', 'black', 'gold']);
  });

  it('standoffs under the mounting holes clear every solder-side wire', () => {
    const HOLE = 2.54;
    const WIRE_RADIUS = 0.5; // thickest wire, boardModel.js POWER_RADIUS
    const reach = MOUNT.standoffHex / Math.sqrt(3) + WIRE_RADIUS + 0.2; // hex corner + wire + 0.2 mm margin
    const distanceToSegment = ([px, pz], [ax, az], [bx, bz]) => {
      const dx = bx - ax;
      const dz = bz - az;
      const t = Math.max(0, Math.min(1, ((px - ax) * dx + (pz - az) * dz) / (dx * dx + dz * dz || 1)));
      return Math.hypot(px - (ax + t * dx), pz - (az + t * dz));
    };
    for (const options of [{}, { channels: [1], power: false }]) {
      const layout = buildLayout(options);
      for (const [ref, hole] of Object.entries(MOUNT_HOLES)) {
        for (const wire of [...layout.buses, ...layout.wires]) {
          for (let index = 0; index < wire.points.length - 1; index += 1) {
            const gap = distanceToSegment(hole, wire.points[index], wire.points[index + 1]) * HOLE;
            expect(gap, `${ref} vs ${wire.net}`).toBeGreaterThan(reach);
          }
        }
      }
    }
  });
});
