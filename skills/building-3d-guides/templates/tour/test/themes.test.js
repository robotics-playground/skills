import { describe, expect, it } from 'vitest';
import { contrastFailures } from '@core/contrast.js';
import { readThemeParam, TOKEN_KEYS } from '@core/themes.js';
import { DEFAULT_TOUR_THEME, extraCssVars, shellTextPairs, TOUR_THEMES, tourTheme } from '../src/theme.js';

describe('tour themes', () => {
  it('offers drawing sheet (default), dark lab and workbench', () => {
    expect(TOUR_THEMES).toEqual(['drawing-sheet', 'dark-lab', 'workbench']);
    expect(DEFAULT_TOUR_THEME).toBe('drawing-sheet');
    expect(tourTheme('soft-toy').id).toBe('drawing-sheet'); // not offered by this shell
    expect(readThemeParam('?theme=workbench', DEFAULT_TOUR_THEME, TOUR_THEMES)).toBe('workbench');
    expect(readThemeParam('?theme=themed-map', DEFAULT_TOUR_THEME, TOUR_THEMES)).toBe('drawing-sheet');
  });

  it('every theme has every core token, the same sheet tokens and scene colours, and stays physical', () => {
    const extraKeys = Object.keys(tourTheme(DEFAULT_TOUR_THEME).extra).sort();
    for (const id of TOUR_THEMES) {
      const theme = tourTheme(id);
      expect(Object.keys(theme.tokens).sort(), id).toEqual([...TOKEN_KEYS].sort());
      expect(Object.keys(theme.extra).sort(), id).toEqual(extraKeys);
      expect(Object.keys(theme.scene.modes).sort(), id).toEqual(['accent', 'ink', 'paper', 'shadedInk']);
      expect(Object.keys(theme.scene.mat).sort(), id).toEqual(['color', 'edge', 'line', 'major', 'mark', 'text']);
      expect(theme.three.look, id).toBe('physical'); // render modes swap materials; no rebuild on switch
      expect(theme.floor.kind, id).toBe('paper');
    }
    expect(extraCssVars(tourTheme('dark-lab'))['--line-soft']).toBe(tourTheme('dark-lab').extra.lineSoft);
  });

  it('line mode is light ink on a dark sheet in dark lab, dark ink on paper otherwise', () => {
    const lum = (hex) => [16, 8, 0].map((shift) => (hex >> shift) & 255).reduce((sum, channel) => sum + channel, 0);
    const dark = tourTheme('dark-lab').scene.modes;
    expect(lum(dark.ink)).toBeGreaterThan(lum(dark.paper));
    for (const id of ['drawing-sheet', 'workbench']) {
      const { modes } = tourTheme(id).scene;
      expect(lum(modes.ink), id).toBeLessThan(lum(modes.paper));
    }
  });

  it('keeps body text at 4.5:1 or more in every theme (ink, muted, accent text, on-accent, status)', () => {
    for (const id of TOUR_THEMES) {
      const theme = tourTheme(id);
      expect(JSON.stringify(contrastFailures(theme.tokens, { extra: shellTextPairs(theme) })), id).toBe('[]');
    }
  });
});
