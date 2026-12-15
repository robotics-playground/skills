import { describe, expect, it } from 'vitest';
import { JOINTS, LENGTHS, WORKCELL } from '../src/data/product.js';
import { forward, gravityTorques, inverse, limitMargins, maxReach, reachCheck, torqueLoad, withinLimits } from '../src/sim/kinematics.js';

const distance = (a, b) => Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);

describe('forward kinematics', () => {
  it('straight arm pointing forward reaches l1 + l2 + l3 at shoulder height', () => {
    const tcp = forward([0, 0, 0, 0]);
    expect(tcp.x).toBeCloseTo(maxReach(), 9);
    expect(tcp.y).toBeCloseTo(0, 9);
    expect(tcp.z).toBeCloseTo(LENGTHS.h0, 9);
    expect(tcp.pitch).toBeCloseTo(0, 9);
  });

  it('yaw 90° turns the arm to +y (left)', () => {
    const tcp = forward([90, 0, 0, 0]);
    expect(tcp.x).toBeCloseTo(0, 9);
    expect(tcp.y).toBeCloseTo(maxReach(), 9);
  });
});

describe('inverse kinematics', () => {
  it('FK(IK(p)) returns p within 0.5 mm over a grid of reachable targets', () => {
    let tested = 0;
    for (let x = -100; x <= 320; x += 20) {
      for (let y = -300; y <= 300; y += 25) {
        for (let z = 0; z <= 380; z += 20) {
          const target = { x, y, z };
          const solution = inverse(target);
          if (!solution.ok) continue;
          tested += 1;
          expect(withinLimits(solution.q)).toBe(true);
          expect(distance(forward(solution.q), target)).toBeLessThan(0.5);
          expect(forward(solution.q).pitch).toBeCloseTo(solution.pitch, 6);
        }
      }
    }
    expect(tested).toBeGreaterThan(1500);
  });

  it('IK(FK(q)) reaches the same point for random poses inside the limits', () => {
    let seed = 7;
    const random = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
    let tested = 0;
    for (let index = 0; index < 400; index += 1) {
      const q = JOINTS.map((joint) => joint.min + random() * (joint.max - joint.min));
      const tcp = forward(q);
      if (!reachCheck(tcp).ok) continue;
      const solution = inverse(tcp, { pitch: tcp.pitch });
      if (!solution.ok) continue; // the elbow-down twin of q may be the only pose
      tested += 1;
      expect(distance(forward(solution.q), tcp)).toBeLessThan(0.5);
    }
    expect(tested).toBeGreaterThan(100);
  });

  it('prefers a straight-down tool for bench picks', () => {
    const [x, y] = WORKCELL.blocks[0].at;
    const solution = inverse({ x, y, z: 16.5 });
    expect(solution.ok).toBe(true);
    expect(solution.pitch).toBe(-90);
  });

  it('rejects unreachable targets with a reason', () => {
    expect(inverse({ x: 400, y: 0, z: 110 })).toMatchObject({ ok: false, q: null });
    expect(inverse({ x: 400, y: 0, z: 110 }).reason).toMatch(/OUT OF REACH/);
    expect(inverse({ x: 150, y: 0, z: -5 }).reason).toBe('BELOW BENCH');
    expect(inverse({ x: 30, y: 10, z: 20 }).reason).toBe('INSIDE BASE KEEP-OUT');
    expect(inverse({ x: 0, y: 0, z: 110 + maxReach() + 1 }).ok).toBe(false);
  });

  it('never returns a pose outside the joint limits', () => {
    for (let yaw = -180; yaw <= 180; yaw += 15) {
      for (const radius of [120, 200, 280]) {
        const target = { x: radius * Math.cos((yaw * Math.PI) / 180), y: radius * Math.sin((yaw * Math.PI) / 180), z: 60 };
        const solution = inverse(target);
        if (Math.abs(yaw) > 135) expect(solution.ok).toBe(false); // base yaw limit ±135°
        if (solution.ok) expect(limitMargins(solution.q).every((margin) => margin >= -1e-6)).toBe(true);
      }
    }
  });
});

describe('torque estimate', () => {
  it('arm held straight out loads the shoulder most; payload adds load', () => {
    const torques = gravityTorques([0, 0, 0, 0]);
    expect(torques[0]).toBe(0);
    expect(torques[1]).toBeGreaterThan(torques[2]);
    expect(torques[2]).toBeGreaterThan(torques[3]);
    expect(torqueLoad([0, 0, 0, 0], 150)[1]).toBeGreaterThan(torqueLoad([0, 0, 0, 0], 0)[1]);
  });

  it('arm straight up has no gravity torque', () => {
    for (const torque of gravityTorques([0, 90, 0, 0])) expect(Math.abs(torque)).toBeLessThan(1e-9);
  });

  it('rated payload at 250 mm stays at or under 50 % shoulder torque', () => {
    const solution = inverse({ x: 250, y: 0, z: 110 }, { pitch: 0 });
    expect(solution.ok).toBe(true);
    expect(torqueLoad(solution.q, 150)[1]).toBeLessThanOrEqual(50);
  });
});

describe('reach envelope', () => {
  it('reachAtHeight is the outer edge of what IK reaches', async () => {
    const { reachAtHeight } = await import('../src/sim/kinematics.js');
    for (const z of [12.5, 60, 150]) {
      const r = reachAtHeight(z);
      expect(r).toBeGreaterThan(200);
      expect(inverse({ x: r - 0.5, y: 0, z }).ok).toBe(true);
      expect(inverse({ x: r + 0.5, y: 0, z }).ok).toBe(false);
    }
  });
});
