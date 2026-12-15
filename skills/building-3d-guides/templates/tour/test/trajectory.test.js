import { describe, expect, it } from 'vitest';
import { JOINTS } from '../src/data/product.js';
import { planJointMove, sampleTrapezoid, stretchTrapezoid, trapezoid } from '../src/sim/trajectory.js';

const EPS = 1e-6;

function checkProfile(profile, vmax, amax, distance) {
  const steps = 2000;
  let previous = sampleTrapezoid(profile, 0);
  const dt = profile.duration / steps;
  for (let index = 1; index <= steps; index += 1) {
    const state = sampleTrapezoid(profile, index * dt);
    expect(Math.abs(state.v)).toBeLessThanOrEqual(vmax + EPS);
    expect(Math.abs(state.a)).toBeLessThanOrEqual(amax + EPS);
    // velocity from positions agrees with the reported velocity limit too
    expect(Math.abs(state.s - previous.s) / dt).toBeLessThanOrEqual(vmax + 1e-3);
    expect(Math.abs(state.v - previous.v) / dt).toBeLessThanOrEqual(amax + 1e-3);
    previous = state;
  }
  const end = sampleTrapezoid(profile, profile.duration);
  expect(end.s).toBeCloseTo(distance, 9);
  expect(end.v).toBeCloseTo(0, 9);
}

describe('trapezoid profile', () => {
  it('long move: accelerate, cruise at vmax, decelerate, stop on the target', () => {
    const profile = trapezoid(180, 90, 300);
    expect(profile.tFlat).toBeGreaterThan(0);
    expect(profile.v).toBe(90);
    checkProfile(profile, 90, 300, 180);
  });

  it('short move becomes a triangle below vmax', () => {
    const profile = trapezoid(-10, 90, 300);
    expect(profile.tFlat).toBe(0);
    expect(profile.v).toBeLessThan(90);
    checkProfile(profile, 90, 300, -10);
  });

  it('stretched profile lasts exactly the given time and stays inside the limits', () => {
    const fast = trapezoid(40, 120, 400);
    const slow = stretchTrapezoid(40, 400, fast.duration * 2.5);
    expect(slow.duration).toBeCloseTo(fast.duration * 2.5, 9);
    checkProfile(slow, 120, 400, 40);
  });

  it('zero distance is a no-op', () => {
    expect(trapezoid(0, 10, 10).duration).toBe(0);
    expect(sampleTrapezoid(trapezoid(0, 10, 10), 1).s).toBe(0);
  });
});

describe('synchronised joint move', () => {
  it('all joints finish together, inside their limits, on the target', () => {
    const from = [0, 100, -110, -60];
    const to = [-120, 30, -20, -100];
    const move = planJointMove(from, to, JOINTS);
    move.profiles.forEach((profile, index) => {
      expect(profile.duration).toBeCloseTo(move.duration, 9);
      checkProfile(profile, JOINTS[index].vmax, JOINTS[index].amax, to[index] - from[index]);
    });
    const end = move.sample(move.duration);
    expect(end.done).toBe(true);
    end.q.forEach((angle, index) => expect(angle).toBeCloseTo(to[index], 9));
  });
});
