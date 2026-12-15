import { describe, expect, it } from 'vitest';
import { angleToPulse, deadbandDegrees, initialState, motorDuty, pulseToAngle, SERVO_PARAMS, ServoSim, stepServo } from '../src/sim/servo.js';

const run = (state, seconds, dt = 1 / 60, each = () => {}) => {
  let current = state;
  for (let t = 0; t < seconds; t += dt) {
    current = stepServo(current, dt);
    each(current);
  }
  return current;
};

describe('servo control loop', () => {
  it('maps pulse width to target angle (1000 / 1500 / 2000 µs) and back', () => {
    expect(pulseToAngle(1000)).toBe(-SERVO_PARAMS.travel);
    expect(pulseToAngle(1500)).toBe(0);
    expect(pulseToAngle(2000)).toBe(SERVO_PARAMS.travel);
    expect(pulseToAngle(2600)).toBe(SERVO_PARAMS.travel); // clamped
    expect(angleToPulse(pulseToAngle(1720))).toBeCloseTo(1720);
  });

  it('P control: no drive inside the dead band, saturates for big errors', () => {
    expect(motorDuty(deadbandDegrees() * 0.9)).toBe(0);
    expect(motorDuty(5)).toBeCloseTo(5 * SERVO_PARAMS.kp);
    expect(motorDuty(90)).toBe(1);
    expect(motorDuty(-90)).toBe(-1);
  });

  for (const [from, to] of [[1500, 2000], [1500, 1000], [1000, 2000], [1800, 1650]]) {
    it(`converges from ${from} to ${to} µs within tolerance and stays`, () => {
      let state = { ...initialState(), pulseUs: from, latchedUs: from, angle: pulseToAngle(from), target: pulseToAngle(from) };
      state = { ...state, pulseUs: to };
      state = run(state, 1.2);
      expect(Math.abs(pulseToAngle(to) - state.angle)).toBeLessThan(1);
      const later = run(state, 1);
      expect(Math.abs(pulseToAngle(to) - later.angle)).toBeLessThan(1);
      expect(Math.abs(later.speed)).toBeLessThan(1);
    });
  }

  it('never turns faster than the gear-ratio speed limit', () => {
    let worst = 0;
    let state = { ...initialState(), pulseUs: 1000 };
    const watch = (s) => { worst = Math.max(worst, Math.abs(s.speed)); };
    state = run(state, 1, 1 / 60, watch);
    state = run({ ...state, pulseUs: 2000 }, 1, 1 / 30, watch);
    run({ ...state, pulseUs: 1000 }, 1, 0.1, watch); // big frame steps too
    expect(worst).toBeLessThanOrEqual(SERVO_PARAMS.maxSpeed + 1e-9);
    expect(worst).toBeGreaterThan(SERVO_PARAMS.maxSpeed * 0.95); // a full-travel move reaches it
    // 120° at ≤ 260 °/s cannot take less than 0.46 s
    let probe = { ...initialState(), pulseUs: 1000, latchedUs: 1000, angle: -60 };
    probe = run({ ...probe, pulseUs: 2000 }, 0.4);
    expect(probe.angle).toBeLessThan(60 - 1);
  });

  it('latches the pulse once per 20 ms frame', () => {
    const state = stepServo({ ...initialState(), pulseUs: 2000 }, 0.019);
    expect(state.target).toBe(0);
    expect(stepServo(state, 0.002).target).toBe(SERVO_PARAMS.travel);
  });

  it('ServoSim keeps one history sample per frame, capped at 4 s', () => {
    const sim = new ServoSim();
    sim.setPulse(1900);
    for (let i = 0; i < 600; i += 1) sim.step(1 / 60);
    expect(sim.history).toHaveLength(200);
    expect(Math.abs(sim.history.at(-1).error)).toBeLessThan(1);
  });
});
