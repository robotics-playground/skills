import { describe, expect, it } from 'vitest';
import { PRODUCT, WORKCELL } from '../src/data/product.js';
import { ArmSim, restHeight } from '../src/sim/arm.js';
import { withinLimits } from '../src/sim/kinematics.js';

function runDemo(sim, maxSeconds = 120, dt = 1 / 120) {
  sim.startDemo();
  let t = 0;
  while (sim.state.demo && t < maxSeconds) {
    sim.step(dt);
    expect(withinLimits(sim.state.q)).toBe(true);
    // TCP stays at or under the product's max TCP speed (sampling error allowance 3 %)
    expect(sim.state.tcpSpeed).toBeLessThanOrEqual(PRODUCT.maxTcpSpeed.value * 1.03);
    t += dt;
  }
  return t;
}

describe('pick-and-place demo', () => {
  it('moves every block from the tray to its place and goes home', () => {
    const sim = new ArmSim();
    const seconds = runDemo(sim);
    expect(sim.lastDemo.done).toBe(true);
    expect(seconds).toBeLessThan(120);
    WORKCELL.places.forEach(([x, y], index) => {
      const block = sim.blockById(WORKCELL.blocks[index].id);
      expect(Math.hypot(block.x - x, block.y - y)).toBeLessThan(1);
      expect(block.z).toBeCloseTo(restHeight(x, y), 6);
    });
    expect(sim.state.held).toBe(null);
    expect(sim.state.note).toBe('DEMO DONE');
  });

  it('logs the phases in order for each block', () => {
    const sim = new ArmSim();
    runDemo(sim);
    const first = sim.lastDemo.log.filter((line) => line.startsWith('B1')).map((line) => line.split(' ')[1]);
    expect(first).toEqual(['open', 'approach', 'descend', 'grip', 'lift', 'carry', 'lower', 'release', 'retreat']);
  });

  it('power off stops the routine', () => {
    const sim = new ArmSim();
    sim.startDemo();
    for (let index = 0; index < 120; index += 1) sim.step(1 / 60);
    sim.setPower(false);
    expect(sim.state.demo).toBe(null);
    expect(sim.setTarget({ x: 200, y: 0, z: 100 }).reason).toBe('POWER OFF');
  });
});

describe('arm sim', () => {
  it('unreachable target leaves the arm still and says why', () => {
    const sim = new ArmSim();
    const before = [...sim.state.q];
    const result = sim.setTarget({ x: 500, y: 0, z: 50 });
    expect(result.ok).toBe(false);
    expect(sim.state.reachable).toBe(false);
    expect(sim.state.note).toMatch(/OUT OF REACH/);
    sim.step(0.5);
    expect(sim.state.q).toEqual(before);
  });

  it('reaches a target and reports zero speed at rest', () => {
    const sim = new ArmSim();
    sim.setTarget({ x: 200, y: -80, z: 60 });
    for (let index = 0; index < 600 && sim.busy; index += 1) sim.step(1 / 60);
    sim.step(1 / 60);
    const { tcp } = sim.state;
    expect(Math.hypot(tcp.x - 200, tcp.y + 80, tcp.z - 60)).toBeLessThan(0.5);
    expect(sim.state.tcpSpeed).toBeCloseTo(0, 6);
    expect(sim.state.note).toBe('AT TARGET');
  });
});
