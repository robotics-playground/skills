import { beforeAll, describe, expect, it } from 'vitest';
import { advance, createState, createWorld, step } from '../src/sim/fleetSim.js';

const world = createWorld();
const HOUR = 36000; // steps of 0.1 s

function run(seed, steps, onTick) {
  const state = createState(world, seed);
  for (let i = 0; i < steps; i += 1) {
    step(world, state);
    onTick?.(state);
  }
  return state;
}

describe('determinism', () => {
  it('same seed, same steps: same state', () => {
    const a = run(11, 6000);
    const b = run(11, 6000);
    expect(JSON.stringify(b)).toBe(JSON.stringify(a));
  });

  it('a different seed gives a different run', () => {
    expect(JSON.stringify(run(12, 3000))).not.toBe(JSON.stringify(run(11, 3000)));
  });

  it('advance() runs fixed steps whatever the frame times', () => {
    const a = createState(world, 5);
    const b = createState(world, 5);
    for (let i = 0; i < 600; i += 1) advance(world, a, 1 / 60);
    for (let i = 0; i < 200; i += 1) advance(world, b, 0.05);
    expect(a.tick).toBe(b.tick);
    expect(JSON.stringify({ ...a, acc: 0 })).toBe(JSON.stringify({ ...b, acc: 0 }));
  });

  it('a cloned state continues exactly like the original (no hidden state)', () => {
    const a = run(3, 2000);
    const b = structuredClone(a);
    for (let i = 0; i < 2000; i += 1) {
      step(world, a);
      step(world, b);
    }
    expect(JSON.stringify(b)).toBe(JSON.stringify(a));
  });
});

describe('one hour of operation', () => {
  const ticks = { overlaps: [], tooClose: [], minBattery: 100, chargingDrops: [] };
  let state;

  beforeAll(() => {
    const previous = new Map();
    state = run(7, HOUR, (current) => {
      const owner = new Map();
      for (const robot of current.robots) {
        ticks.minBattery = Math.min(ticks.minBattery, robot.battery);
        for (const cell of robot.held) {
          if (owner.has(cell)) ticks.overlaps.push([current.t, cell, owner.get(cell), robot.id]);
          owner.set(cell, robot.id);
        }
        const before = previous.get(robot.id);
        if (before && before.mode === 'charging' && robot.mode === 'charging' && robot.battery < before.battery) ticks.chargingDrops.push(robot.id);
        previous.set(robot.id, { mode: robot.mode, battery: robot.battery });
      }
      // Bodies: AMRs are about 1 m long; centres closer than a cell edge apart would overlap.
      const amrs = current.robots;
      for (let i = 0; i < amrs.length; i += 1) for (let j = i + 1; j < amrs.length; j += 1) {
        if (Math.hypot(amrs[i].x - amrs[j].x, amrs[i].z - amrs[j].z) < world.CELL - 1e-6) ticks.tooClose.push([current.t, amrs[i].id, amrs[j].id]);
      }
    });
  });

  it('no two robots ever hold the same cell, and bodies never come closer than one cell', () => {
    expect(ticks.overlaps).toEqual([]);
    expect(ticks.tooClose).toEqual([]);
  });

  it('the reservation table matches what the robots hold', () => {
    const held = Object.fromEntries(state.robots.flatMap((robot) => robot.held.map((cell) => [cell, robot.id])));
    expect(Object.fromEntries(Object.entries(state.reservations).map(([cell, id]) => [Number(cell), id]))).toEqual(held);
  });

  it('battery never drops below 0 (the charging rule keeps it above 5 %)', () => {
    expect(ticks.minBattery).toBeGreaterThanOrEqual(0);
    expect(ticks.minBattery).toBeGreaterThan(5);
    expect(state.robots.every((robot) => robot.battery >= 0 && robot.battery <= 100)).toBe(true);
  });

  it('charging raises the battery and is metered by the charger', () => {
    expect(ticks.chargingDrops).toEqual([]);
    const chargers = world.ZONES.filter((zone) => zone.kind === 'charger');
    for (const zone of chargers) {
      expect(state.zones[zone.id].sessions, zone.id).toBeGreaterThan(0);
      expect(state.zones[zone.id].energyKwh, zone.id).toBeGreaterThan(0);
    }
  });

  it('charging a robot raises its battery step by step', () => {
    const fresh = createState(world, 1);
    const robot = fresh.robots.find((candidate) => candidate.id === 'A-01');
    robot.battery = 20;
    let before = { battery: 20, mode: robot.mode };
    let rose = 0;
    let peak = 0;
    for (let i = 0; i < 3000; i += 1) {
      step(world, fresh);
      if (robot.mode === 'charging' && before.mode === 'charging') {
        expect(robot.battery).toBeGreaterThan(before.battery);
        rose += 1;
        peak = Math.max(peak, robot.battery);
      }
      if (before.mode === 'charging' && robot.mode !== 'charging') break; // charged enough, back to work
      before = { battery: robot.battery, mode: robot.mode };
    }
    expect(rose).toBeGreaterThan(10);
    expect(peak).toBeGreaterThanOrEqual(80); // a charging robot takes a job again only from 80 %
  });

  it('every job created more than T ago is done, and took at most T', () => {
    const T = 300;
    const late = state.jobs.filter((job) => (job.status === 'done' ? job.doneAt - job.createdAt > T : state.t - job.createdAt > T));
    expect(late.map((job) => `${job.id} ${job.kind} ${job.status}`)).toEqual([]);
  });

  it('the fleet does real work: stations fed, tugger runs, stock conserved', () => {
    expect(state.totals.done).toBeGreaterThan(200);
    expect(state.totals.boxes).toBeGreaterThan(60);
    expect(state.totals.delivered).toBeGreaterThan(30);
    for (const zone of world.ZONES) {
      const z = state.zones[zone.id];
      expect(z.totes, zone.id).toBeGreaterThanOrEqual(0);
      if (zone.capacity) expect(z.totes + z.inbound, zone.id).toBeLessThanOrEqual(zone.capacity);
      expect(z.reserved, zone.id).toBeLessThanOrEqual(z.totes);
    }
  });
});
