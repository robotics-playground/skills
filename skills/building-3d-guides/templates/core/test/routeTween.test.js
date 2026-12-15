import { describe, expect, it } from 'vitest';
import { formatRoute, parseRoute } from '../src/routeHash.js';
import { easeInOutCubic, lerp, tween, unit } from '../src/tween.js';

describe('routeHash', () => {
  it('parses path hashes and drops empty segments', () => {
    expect(parseRoute('#/qos/3')).toEqual(['qos', '3']);
    expect(parseRoute('#qos/3/')).toEqual(['qos', '3']);
    expect(parseRoute('')).toEqual([]);
    expect(parseRoute(undefined)).toEqual([]);
  });

  it('round-trips encoded segments', () => {
    const hash = formatRoute(['a b', 'ü/x', 4]);
    expect(hash).toBe('#/a%20b/%C3%BC%2Fx/4');
    expect(parseRoute(hash)).toEqual(['a b', 'ü/x', '4']);
    expect(formatRoute([])).toBe('');
    expect(formatRoute(['x', null, ''])).toBe('#/x');
  });
});

describe('tween', () => {
  it('eases from 0 to 1 symmetrically', () => {
    expect(easeInOutCubic(0)).toBe(0);
    expect(easeInOutCubic(1)).toBe(1);
    expect(easeInOutCubic(0.5)).toBeCloseTo(0.5);
    expect(easeInOutCubic(0.25) + easeInOutCubic(0.75)).toBeCloseTo(1);
    expect(unit(-2)).toBe(0);
    expect(lerp(2, 6, 0.25)).toBe(3);
  });

  it('ends at once when motion is reduced', () => {
    const calls = [];
    tween(1, (t) => calls.push(t), { reduced: true });
    expect(calls).toEqual([1]);
  });
});
