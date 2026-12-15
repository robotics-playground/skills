import { describe, expect, it } from 'vitest';
import { contrastFailures, contrastRatio, flatten, parseColor } from '../src/contrast.js';
import { THEMES } from '../src/themes.js';

describe('contrast', () => {
  it('reads hex and rgba colours', () => {
    expect(parseColor('#fff')).toEqual([255, 255, 255, 1]);
    expect(parseColor('#1d2433')).toEqual([29, 36, 51, 1]);
    expect(parseColor('rgba(0, 0, 0, 0.5)')).toEqual([0, 0, 0, 0.5]);
    expect(() => parseColor('transparent')).toThrow();
  });

  it('gives the WCAG ratios for black/white and equal colours', () => {
    expect(contrastRatio('#000000', '#ffffff')).toBeCloseTo(21, 5);
    expect(contrastRatio('#777777', '#777777')).toBeCloseTo(1, 5);
    expect(contrastRatio('#767676', '#ffffff')).toBeGreaterThan(4.5); // the classic lightest grey that passes
  });

  it('lays a translucent background over the backdrop', () => {
    expect(flatten('rgba(0, 0, 0, 0.5)', '#ffffff')).toEqual([127.5, 127.5, 127.5]);
    // Light text on a dark glass card over a dark page passes; over a white page the same card is mid grey.
    expect(contrastRatio('#e6edf5', 'rgba(20, 25, 34, 0.88)', '#0b0e13')).toBeGreaterThan(12);
    expect(contrastRatio('#e6edf5', 'rgba(20, 25, 34, 0.5)', '#ffffff')).toBeLessThan(4.5);
  });

  it('the world and tour themes keep body text at 4.5:1 or more', () => {
    for (const id of ['soft-toy', 'drawing-sheet', 'dark-lab']) {
      expect(contrastFailures(THEMES[id].tokens), id).toEqual([]);
    }
  });
});
