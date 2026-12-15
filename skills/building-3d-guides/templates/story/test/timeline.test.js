import { describe, expect, it } from 'vitest';
import { STOPS } from '../src/data/story.js';
import { cameraPosition, frameDistance, hashForStop, KEYS, progressOfStop, STOP_COUNT, stateAt, stopAt, stopFromHash } from '../src/story/timeline.js';

const SAMPLES = 4000;
const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

describe('story timeline', () => {
  it('has one key per stop and eight stops', () => {
    expect(STOP_COUNT).toBe(8);
    expect(KEYS).toHaveLength(STOPS.length);
  });

  it('is continuous: no camera or channel jump between adjacent progress values', () => {
    let previous = stateAt(0);
    let worstMove = 0;
    for (let i = 1; i <= SAMPLES; i += 1) {
      const state = stateAt(i / SAMPLES);
      const move = distance(cameraPosition(state.camera), cameraPosition(previous.camera));
      const look = distance(state.camera.target, previous.camera.target);
      worstMove = Math.max(worstMove, move);
      // Largest key-to-key camera travel is ~120 mm; spread over 1/7 of the scroll with a hold, one sample
      // (1/4000) may move it at most ~1.5 mm. 3 mm is a clear jump.
      expect(move).toBeLessThan(3);
      expect(look).toBeLessThan(3);
      for (const channel of ['lid', 'gears', 'base', 'cut']) expect(Math.abs(state[channel] - previous[channel])).toBeLessThan(0.02);
      for (const value of [...cameraPosition(state.camera), state.lid, state.cut]) expect(Number.isFinite(value)).toBe(true);
      previous = state;
    }
    expect(worstMove).toBeGreaterThan(0); // the camera does move
  });

  it('is monotonic: the stop index and the blend inside a segment never go backwards', () => {
    let previous = stateAt(0);
    for (let i = 1; i <= SAMPLES; i += 1) {
      const state = stateAt(i / SAMPLES);
      expect(state.stop).toBeGreaterThanOrEqual(previous.stop);
      expect(state.from).toBeGreaterThanOrEqual(previous.from);
      if (state.from === previous.from && state.to === previous.to) expect(state.blend).toBeGreaterThanOrEqual(previous.blend - 1e-12);
      previous = state;
    }
  });

  it('reaches every stop and shows exactly its key there', () => {
    for (let index = 0; index < STOP_COUNT; index += 1) {
      const p = progressOfStop(index);
      expect(stopAt(p)).toBe(index);
      const state = stateAt(p);
      expect(state.stop).toBe(index);
      expect(state.camera.target).toEqual(KEYS[index].camera.target);
      expect(state.camera.distance).toBeCloseTo(KEYS[index].camera.distance);
      expect(state.labels).toEqual(STOPS[index].labels);
    }
  });

  it('holds still near a stop (the reader can read the card)', () => {
    const p = progressOfStop(3);
    const nudge = 0.1 / (STOP_COUNT - 1); // 10 % of a segment
    expect(stateAt(p + nudge).camera).toEqual(stateAt(p).camera);
    expect(stateAt(p - nudge).camera).toEqual(stateAt(p).camera);
  });

  it('reduced motion snaps to the nearest stop (instant cut)', () => {
    const between = (progressOfStop(2) + progressOfStop(3)) / 2 - 0.01;
    const state = stateAt(between, { reducedMotion: true });
    expect(state.camera).toEqual(KEYS[2].camera);
    expect(state.cut).toBe(KEYS[2].cut);
  });

  it('hash round-trips for every stop; numbers and junk are handled', () => {
    for (let index = 0; index < STOP_COUNT; index += 1) expect(stopFromHash(hashForStop(index))).toBe(index);
    expect(hashForStop(0)).toBe('#outside');
    expect(hashForStop(3)).toBe('#gears');
    expect(stopFromHash('#4')).toBe(3);
    expect(stopFromHash('#nope')).toBe(0);
    expect(stopFromHash('')).toBe(0);
  });

  it('every label and focus ref is a real part', async () => {
    const { PARTS } = await import('../src/data/servo.js');
    for (const key of KEYS) for (const ref of key.focus ?? []) expect(PARTS[ref], ref).toBeTruthy();
    for (const stop of STOPS) for (const ref of stop.labels) expect(PARTS[ref], ref).toBeTruthy();
  });

  it('tall screens move the camera back', () => {
    expect(frameDistance(100, 16 / 9)).toBe(100);
    expect(frameDistance(100, 390 / 844)).toBeGreaterThan(150);
  });
});
