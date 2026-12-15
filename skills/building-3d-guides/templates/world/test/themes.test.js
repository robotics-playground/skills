import { describe, expect, it } from 'vitest';
import { contrastFailures } from '@core/contrast.js';
import { readThemeParam, TOKEN_KEYS } from '@core/themes.js';
import { DEFAULT_WORLD_THEME, extraCssVars, shellTextPairs, WORLD_THEMES, worldTheme } from '../src/theme.js';
import { MODE_LIGHT, PALETTE, PALETTES, usePalette } from '../src/three/palette.js';
import { ROBOT_STATUS } from '../src/sim/selectors.js';

describe('world themes', () => {
  it('offers soft toy (default), dark lab and themed map', () => {
    expect(WORLD_THEMES).toEqual(['soft-toy', 'dark-lab', 'themed-map']);
    expect(DEFAULT_WORLD_THEME).toBe('soft-toy');
    expect(worldTheme('cutaway-textbook').id).toBe('soft-toy'); // not offered by this shell
    expect(readThemeParam('?theme=dark-lab', DEFAULT_WORLD_THEME, WORLD_THEMES)).toBe('dark-lab');
    expect(readThemeParam('?theme=workbench', DEFAULT_WORLD_THEME, WORLD_THEMES)).toBe('soft-toy');
  });

  it('every theme has every core token, the same shell tokens and a 3D palette with every key', () => {
    const extraKeys = Object.keys(worldTheme('soft-toy').extra).sort();
    const paletteKeys = Object.keys(PALETTES['soft-toy']).sort();
    for (const id of WORLD_THEMES) {
      const theme = worldTheme(id);
      expect(Object.keys(theme.tokens).sort(), id).toEqual([...TOKEN_KEYS].sort());
      expect(Object.keys(theme.extra).sort(), id).toEqual(extraKeys);
      expect(Object.keys(PALETTES[id]).sort(), id).toEqual(paletteKeys);
      expect(Object.keys(PALETTES[id].modeLight).sort(), id).toEqual(Object.keys(ROBOT_STATUS).sort());
    }
    expect(extraCssVars(worldTheme('dark-lab'))['--green-soft']).toBe(worldTheme('dark-lab').extra.greenSoft);
  });

  it('keeps body text at 4.5:1 or more in every theme (ink, muted, accent text, on-accent, pills)', () => {
    for (const id of WORLD_THEMES) {
      const theme = worldTheme(id);
      expect(JSON.stringify(contrastFailures(theme.tokens, { extra: shellTextPairs(theme) })), id).toBe('[]');
    }
  });

  it('usePalette switches the shared palette and status lights in place', () => {
    const palette = PALETTE;
    usePalette('dark-lab');
    expect(PALETTE).toBe(palette);
    expect(PALETTE.accent).toBe(PALETTES['dark-lab'].accent);
    expect(PALETTE.glow).toBe(true);
    expect(MODE_LIGHT.charging).toBe(PALETTES['dark-lab'].modeLight.charging);
    usePalette('themed-map');
    expect(PALETTE.groundVisible).toBe(false);
    usePalette('soft-toy');
    expect(PALETTE.accent).toBe(0x2f5bea);
    expect(PALETTE.glow).toBe(false);
  });
});
