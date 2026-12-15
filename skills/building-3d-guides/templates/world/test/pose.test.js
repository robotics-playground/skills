import { describe, expect, it } from 'vitest';
import { advance, createState, createWorld, poseAt, step } from '../src/sim/fleetSim.js';

const world = createWorld();

// The screen draws much more often than the 0.1 s simulation step. Between two steps a robot must be drawn
// part of the way from its last pose to its new one, or it moves in visible jumps.
describe('render pose between fixed steps', () => {
  function movingState() {
    const state = createState(world, 3);
    for (let i = 0; i < 400; i += 1) step(world, state);
    return state;
  }

  it('right after a step the pose is the pose before that step', () => {
    const state = movingState();
    const before = state.robots.map((r) => ({ x: r.x, z: r.z }));
    advance(world, state, world.RULES.step); // exactly one step, acc = 0
    state.robots.forEach((robot, i) => {
      const pose = poseAt(world, state, robot);
      expect(pose.x).toBeCloseTo(before[i].x, 6);
      expect(pose.z).toBeCloseTo(before[i].z, 6);
    });
  });

  it('half way to the next step the pose is half way', () => {
    const state = movingState();
    advance(world, state, world.RULES.step * 1.5); // one step done, half a step in acc
    const moving = state.robots.find((r) => Math.hypot(r.x - r.px, r.z - r.pz) > 1e-3);
    expect(moving).toBeTruthy();
    const pose = poseAt(world, state, moving);
    expect(pose.x).toBeCloseTo((moving.px + moving.x) / 2, 6);
    expect(pose.z).toBeCloseTo((moving.pz + moving.z) / 2, 6);
  });

  it('heading blends the short way round', () => {
    const state = createState(world, 1);
    const robot = state.robots[0];
    Object.assign(robot, { ph: Math.PI - 0.1, heading: -Math.PI + 0.1, px: robot.x, pz: robot.z, pl: robot.lift });
    state.acc = world.RULES.step / 2;
    const { heading } = poseAt(world, state, robot);
    expect(Math.abs(Math.abs(heading) - Math.PI)).toBeLessThan(1e-6);
  });

  it('a robot without a previous pose is drawn where it is', () => {
    const state = createState(world, 1);
    const robot = state.robots[0];
    state.acc = world.RULES.step / 2;
    expect(poseAt(world, state, robot)).toMatchObject({ x: robot.x, z: robot.z, heading: robot.heading });
  });
});
