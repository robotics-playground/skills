import { describe, expect, it } from 'vitest';
import { createRandom, drawRandom, randomStep, seedFrom } from '@core/seededRandom.js';

describe('seeded random (core)', () => {
  it('is deterministic and in [0, 1)', () => {
    const a = createRandom(42);
    const b = createRandom(42);
    const values = Array.from({ length: 1000 }, () => a.next());
    expect(Array.from({ length: 1000 }, () => b.next())).toEqual(values);
    expect(values.every((value) => value >= 0 && value < 1)).toBe(true);
    expect(new Set(values).size).toBeGreaterThan(990);
  });

  it('keeps its state in a plain field', () => {
    const holder = { rng: 7 };
    const first = drawRandom(holder);
    expect(holder.rng).toBe(randomStep(7)[1]);
    expect(first).toBe(randomStep(7)[0]);
  });

  it('seeds from text', () => {
    expect(seedFrom('demo')).toBe(seedFrom('demo'));
    expect(seedFrom('demo')).not.toBe(seedFrom('demo2'));
    expect(seedFrom(12)).toBe(12);
  });
});
