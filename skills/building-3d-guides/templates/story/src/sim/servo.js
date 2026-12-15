// The servo's control loop, pure (no DOM, no three.js). Every 20 ms frame the board reads the pulse width and
// turns it into a target angle; the potentiometer reports the output angle; the error drives the motor with a
// proportional (P) gain. The motor speeds up with a short time lag and can never beat its no-load speed, which
// the gear ratio turns into the output speed limit.

import { GEARS, SERVO } from '../data/servo.js';
import { outputSpeed, totalRatio } from './gears.js';

const RATIO = totalRatio(GEARS);

/** Default parameters, from servo.js. */
export const SERVO_PARAMS = {
  minUs: SERVO.pulse.min.value,
  maxUs: SERVO.pulse.max.value,
  centreUs: SERVO.pulse.centre.value,
  travel: SERVO.travel.value, // degrees either side of centre at min / max pulse
  deadbandUs: SERVO.pulse.deadband.value,
  frameMs: SERVO.pulse.frame.value,
  maxSpeed: outputSpeed(SERVO.motor.noLoadRpm.value, RATIO), // °/s at the output
  ratio: RATIO,
  kp: 0.05, // duty per degree of error: full drive from 20° error (estimate)
  motorLag: 0.04, // s, motor + gear inertia time constant (estimate)
  stop: 75, // mechanical end stop, degrees (estimate)
  supply: 4.8, // V
  potTravel: SERVO.pot.electricalTravel.value,
};

/** Target angle (degrees) for a pulse width (µs): linear, centre = 0, clamped to the min..max pulse. */
export function pulseToAngle(us, params = SERVO_PARAMS) {
  const half = (params.maxUs - params.minUs) / 2;
  const clamped = Math.min(params.maxUs, Math.max(params.minUs, us));
  return ((clamped - params.centreUs) / half) * params.travel;
}

/** Pulse width (µs) that asks for `degrees`. Inverse of pulseToAngle inside the travel. */
export function angleToPulse(degrees, params = SERVO_PARAMS) {
  const half = (params.maxUs - params.minUs) / 2;
  return params.centreUs + (degrees / params.travel) * half;
}

/** Dead band in degrees: errors smaller than this leave the motor off (no buzzing). */
export const deadbandDegrees = (params = SERVO_PARAMS) => (params.deadbandUs / ((params.maxUs - params.minUs) / 2)) * params.travel;

/** Motor duty -1..1 for an error (degrees): P control with dead band and saturation. */
export function motorDuty(error, params = SERVO_PARAMS) {
  if (Math.abs(error) <= deadbandDegrees(params)) return 0;
  return Math.min(1, Math.max(-1, params.kp * error));
}

/** A fresh state at angle 0 with a centre pulse. */
export function initialState(params = SERVO_PARAMS) {
  return { time: 0, pulseUs: params.centreUs, latchedUs: params.centreUs, frame: 0, target: 0, angle: 0, speed: 0, duty: 0, error: 0 };
}

/**
 * Advance a state by `seconds` (new object; the input is not changed). The pulse is latched once per frame
 * (20 ms), like the real board. Internal sub-steps of at most 1 ms keep the motor lag stable.
 */
export function stepServo(state, seconds, params = SERVO_PARAMS) {
  const next = { ...state };
  let left = Math.max(0, seconds);
  while (left > 1e-9) {
    const dt = Math.min(left, 0.001);
    left -= dt;
    next.time += dt;
    next.frame += dt * 1000;
    if (next.frame >= params.frameMs) {
      next.frame -= params.frameMs;
      next.latchedUs = next.pulseUs;
    }
    next.target = pulseToAngle(next.latchedUs, params);
    next.error = next.target - next.angle;
    next.duty = motorDuty(next.error, params);
    // First-order motor: the speed moves toward duty × max speed; dt <= lag keeps it a convex mix (never above max).
    const mix = Math.min(1, dt / params.motorLag);
    next.speed += (next.duty * params.maxSpeed - next.speed) * mix;
    next.angle += next.speed * dt;
    if (Math.abs(next.angle) > params.stop) {
      next.angle = Math.sign(next.angle) * params.stop;
      next.speed = 0;
    }
  }
  next.error = next.target - next.angle;
  return next;
}

/** Potentiometer wiper voltage for an output angle (centre = half the supply). */
export const potVoltage = (angle, params = SERVO_PARAMS) => params.supply * (0.5 + angle / params.potTravel);

/** Motor speed (rpm) for an output speed (°/s). */
export const motorRpm = (outputDegreesPerSecond, params = SERVO_PARAMS) => (outputDegreesPerSecond * params.ratio) / 6;

/**
 * Simulator the page uses: a state, a pulse setter and a history of one sample per 20 ms frame (for the chart).
 */
export class ServoSim {
  constructor(params = SERVO_PARAMS, { historySeconds = 4 } = {}) {
    this.params = params;
    this.state = initialState(params);
    this.history = [];
    this.historyLength = Math.round((historySeconds * 1000) / params.frameMs);
    this.sampleClock = 0;
  }

  setPulse(us) {
    this.state = { ...this.state, pulseUs: Math.min(this.params.maxUs, Math.max(this.params.minUs, us)) };
  }

  step(seconds) {
    this.state = stepServo(this.state, seconds, this.params);
    this.sampleClock += seconds * 1000;
    while (this.sampleClock >= this.params.frameMs) {
      this.sampleClock -= this.params.frameMs;
      const { time, target, angle, error, duty } = this.state;
      this.history.push({ time, target, angle, error, duty });
      if (this.history.length > this.historyLength) this.history.shift();
    }
    return this.state;
  }
}
