import { describe, expect, it } from 'vitest';
import { holdEase, mixValue, nearestStop, sampleTrack, segmentAt, smootherstep, stopProgress } from '../src/keyframes.js';
import { layoutLeaders } from '../src/leaderLabels.js';
import { approach, scrollProgress, stepIndex, stopScrollTop } from '../src/scrollStory.js';

describe('keyframes', () => {
  it('smootherstep and holdEase run 0 to 1, monotonic, with a hold at both ends', () => {
    expect(smootherstep(0)).toBe(0);
    expect(smootherstep(1)).toBe(1);
    expect(holdEase(0.1, 0.15)).toBe(0);
    expect(holdEase(0.9, 0.15)).toBe(1);
    let previous = -1;
    for (let i = 0; i <= 200; i += 1) {
      const value = holdEase(i / 200, 0.2);
      expect(value).toBeGreaterThanOrEqual(previous);
      previous = value;
    }
  });

  it('segmentAt and stopProgress agree on every stop', () => {
    for (let index = 0; index < 8; index += 1) {
      const p = stopProgress(index, 8);
      expect(nearestStop(p, 8)).toBe(index);
      const segment = segmentAt(p, 8);
      expect(segment.from).toBe(index);
      expect(segment.t).toBeCloseTo(0);
    }
    expect(segmentAt(1, 8)).toEqual({ from: 7, to: 7, t: 0 });
    expect(segmentAt(-3, 8).from).toBe(0);
  });

  it('mixes numbers, arrays and objects; other values switch half way', () => {
    expect(mixValue({ a: [0, 10], b: 2, on: false }, { a: [10, 20], b: 4, on: true }, 0.25)).toEqual({ a: [2.5, 12.5], b: 2.5, on: false });
    expect(mixValue('x', 'y', 0.5)).toBe('y');
  });

  it('sampleTrack holds the key value near each stop', () => {
    const keys = [0, 10, 30];
    expect(sampleTrack(keys, 0).value).toBe(0);
    expect(sampleTrack(keys, 0.5).value).toBe(10);
    expect(sampleTrack(keys, 0.5 + 0.03).value).toBe(10); // inside the hold
    expect(sampleTrack(keys, 0.75).value).toBeCloseTo(20);
    expect(sampleTrack(keys, 1).value).toBe(30);
  });
});

describe('scrollStory helpers', () => {
  it('maps scroll position to progress and back', () => {
    expect(scrollProgress(0, 8000, 1000)).toBe(0);
    expect(scrollProgress(3500, 8000, 1000)).toBeCloseTo(0.5);
    expect(scrollProgress(9000, 8000, 1000)).toBe(1);
    expect(scrollProgress(0, 500, 1000)).toBe(0);
    for (let index = 0; index < 8; index += 1) {
      expect(scrollProgress(stopScrollTop(index, 8, 8000, 1000), 8000, 1000) * 7).toBeCloseTo(index);
    }
  });

  it('approach halves the gap per half-life and snaps when close', () => {
    expect(approach(0, 1, 0.12, 0.12)).toBeCloseTo(0.5);
    expect(approach(0.99999, 1, 0.016)).toBe(1);
    expect(approach(0, 1, 0.016, 0)).toBe(1);
  });

  it('stepIndex clamps at both ends', () => {
    expect(stepIndex(0, -1, 8)).toBe(0);
    expect(stepIndex(7, 1, 8)).toBe(7);
    expect(stepIndex(3, 1, 8)).toBe(4);
  });
});

describe('layoutLeaders', () => {
  const bounds = { left: 0, top: 0, right: 1000, bottom: 600 };
  it('splits anchors into left and right columns that never overlap', () => {
    const items = [
      { id: 'a', x: 400, y: 300, width: 80 }, { id: 'b', x: 420, y: 305, width: 80 },
      { id: 'c', x: 600, y: 200, width: 90 }, { id: 'd', x: 610, y: 210, width: 90 }, { id: 'e', x: 620, y: 212, width: 90 },
    ];
    const placed = layoutLeaders(items, { bounds, center: { x: 500, y: 300 }, offset: 50, rowHeight: 24 });
    expect(placed).toHaveLength(5);
    for (const side of ['left', 'right']) {
      const ys = placed.filter((spot) => spot.side === side).map((spot) => spot.y).sort((a, b) => a - b);
      for (let i = 1; i < ys.length; i += 1) expect(ys[i] - ys[i - 1]).toBeGreaterThanOrEqual(24 - 1e-9);
    }
    const right = placed.filter((spot) => spot.side === 'right');
    expect(new Set(right.map((spot) => spot.x)).size).toBe(1); // one aligned column
    expect(right[0].x).toBe(620 + 50);
    const left = placed.find((spot) => spot.id === 'a');
    expect(left.x + left.width).toBe(400 - 50);
  });

  it('keeps every tag inside the bounds', () => {
    const items = Array.from({ length: 6 }, (_, i) => ({ id: `t${i}`, x: 980, y: 590, width: 120 }));
    for (const spot of layoutLeaders(items, { bounds, center: { x: 500, y: 300 }, rowHeight: 30 })) {
      expect(spot.x).toBeGreaterThanOrEqual(0);
      expect(spot.x + spot.width).toBeLessThanOrEqual(1000);
      expect(spot.y).toBeLessThanOrEqual(600);
      expect(spot.y).toBeGreaterThanOrEqual(0);
    }
  });
});
