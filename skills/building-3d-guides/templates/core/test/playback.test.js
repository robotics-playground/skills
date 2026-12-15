import { describe, expect, it } from 'vitest';
import { Playback, SPEEDS, stepPhase } from '../src/playback.js';

describe('stepPhase', () => {
  it('marks earlier steps done, the current one active, later ones pending', () => {
    expect(stepPhase(0, 2, 0.4)).toEqual({ state: 'done', t: 1 });
    expect(stepPhase(2, 2, 0.4)).toEqual({ state: 'active', t: 0.4 });
    expect(stepPhase(3, 2, 0.4)).toEqual({ state: 'pending', t: 0 });
    expect(stepPhase(2, 2, 1.7).t).toBe(1);
  });
});

describe('Playback', () => {
  const make = () => new Playback({ durations: [1, 2, 1] });

  it('does nothing while paused', () => {
    const playback = make();
    playback.update(5);
    expect([playback.index, playback.progress]).toEqual([0, 0]);
  });

  it('advances by speed and auto-advances with step and complete events', () => {
    const playback = make();
    const steps = [];
    const completed = [];
    playback.on('step', (index) => steps.push(index));
    playback.on('complete', (index) => completed.push(index));
    playback.play();
    playback.update(0.5);
    expect(playback.progress).toBeCloseTo(0.5);
    playback.setSpeed(2);
    playback.update(0.25);
    expect(playback.index).toBe(1);
    expect(steps).toEqual([1]);
    expect(completed).toEqual([0]);
    playback.update(0.5); // 1 s of a 2 s step at 2x: half done
    expect([playback.index, playback.progress]).toEqual([1, 0.5]);
    playback.update(0.5);
    expect(playback.index).toBe(2);
  });

  it('stops at the end, emits end once, and play() restarts from step 0', () => {
    const playback = make();
    let ends = 0;
    playback.on('end', () => { ends += 1; });
    playback.play();
    for (let frame = 0; frame < 100; frame += 1) playback.update(0.1);
    expect(playback.finished).toBe(true);
    expect(playback.playing).toBe(false);
    expect(ends).toBe(1);
    playback.play();
    expect([playback.index, playback.progress, playback.playing]).toEqual([0, 0, true]);
  });

  it('snaps speed to the allowed values and cycles them', () => {
    const playback = make();
    expect(playback.setSpeed(1.6)).toBe(2);
    expect(playback.setSpeed(0.1)).toBe(0.5);
    expect(SPEEDS.map(() => playback.cycleSpeed())).toEqual([1, 2, 0.5]);
  });

  it('steps back and forward within bounds; next completes the current step', () => {
    const playback = make();
    const completed = [];
    playback.on('complete', (index) => completed.push(index));
    playback.back();
    expect(playback.index).toBe(0);
    playback.next();
    playback.next();
    expect(playback.index).toBe(2);
    playback.next();
    expect(playback.finished).toBe(true);
    expect(completed).toEqual([0, 1, 2]);
    playback.back();
    expect([playback.index, playback.progress]).toEqual([1, 0]);
  });

  it('restart goes to step 0 and plays', () => {
    const playback = make();
    playback.seek(2, 0.5);
    playback.restart();
    expect([playback.index, playback.progress, playback.playing]).toEqual([0, 0, true]);
  });

  it('copes with no steps', () => {
    const playback = new Playback();
    playback.play();
    playback.next();
    playback.update(1);
    expect(playback.playing).toBe(false);
    expect(playback.finished).toBe(true);
  });
});
