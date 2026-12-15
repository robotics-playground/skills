import { afterEach, describe, expect, it } from 'vitest';
import { getLook, material, setLook } from '../src/materials.js';
import {
  applyTheme, contourSegments, cssVarName, DEFAULT_THEME, FLOOR_KINDS, fontStack, getTheme, LABEL_STYLES,
  readThemeParam, stageLookOptions, themeCssVars, themeIds, THEMES, TOKEN_KEYS, valueNoise, withThree,
} from '../src/themes.js';

const fakeRoot = () => {
  const vars = {};
  return { vars, dataset: {}, style: { setProperty: (name, value) => { vars[name] = value; } } };
};

afterEach(() => setLook('toon'));

describe('theme registry', () => {
  it('ships the seven theme ids', () => {
    expect(themeIds()).toEqual(['ink-toon', 'workbench', 'cutaway-textbook', 'themed-map', 'soft-toy', 'drawing-sheet', 'dark-lab']);
  });

  it('gives every theme every token, three fonts, a known look, floor kind and label style', () => {
    for (const theme of Object.values(THEMES)) {
      expect(Object.keys(theme.tokens).sort(), theme.id).toEqual([...TOKEN_KEYS].sort());
      expect(Object.keys(theme.fonts).sort(), theme.id).toEqual(['body', 'heading', 'mono']);
      expect(['toon', 'physical'], theme.id).toContain(theme.three.look);
      expect(FLOOR_KINDS, theme.id).toContain(theme.floor.kind);
      expect(LABEL_STYLES, theme.id).toContain(theme.labels);
      expect(theme.callouts.length, theme.id).toBeGreaterThan(0);
    }
  });

  it('falls back to the default theme for an unknown or missing id', () => {
    expect(getTheme('no-such-theme').id).toBe(DEFAULT_THEME);
    expect(getTheme(undefined).id).toBe(DEFAULT_THEME);
    expect(getTheme('workbench').id).toBe('workbench');
  });
});

describe('token to CSS variable mapping', () => {
  it('turns camelCase keys into kebab-case custom properties', () => {
    expect(cssVarName('paper')).toBe('--paper');
    expect(cssVarName('paperGrid')).toBe('--paper-grid');
    expect(cssVarName('onAccent')).toBe('--on-accent');
    expect(cssVarName('radiusSmall')).toBe('--radius-small');
  });

  it('maps every token and the three font stacks', () => {
    const vars = themeCssVars(THEMES.workbench);
    expect(vars['--accent']).toBe('#efb23a');
    expect(vars['--paper-grid']).toBe(THEMES.workbench.tokens.paperGrid);
    expect(vars['--font-head']).toBe("'Oswald', system-ui, sans-serif");
    expect(vars['--font-mono']).toBe(fontStack('JetBrains Mono', 'mono'));
    expect(Object.keys(vars)).toHaveLength(TOKEN_KEYS.length + 3);
  });
});

describe('readThemeParam', () => {
  it('reads ?theme=<id>', () => {
    expect(readThemeParam('?theme=themed-map')).toBe('themed-map');
    expect(readThemeParam('?low=1&theme=workbench')).toBe('workbench');
  });

  it('uses the fallback when missing, unknown or not offered by the shell', () => {
    expect(readThemeParam('', 'workbench')).toBe('workbench');
    expect(readThemeParam('?theme=neon', 'workbench')).toBe('workbench');
    expect(readThemeParam('?theme=dark-lab', 'ink-toon', ['ink-toon', 'workbench'])).toBe('ink-toon');
    expect(readThemeParam('?theme=neon', 'also-unknown')).toBe(DEFAULT_THEME);
  });
});

describe('stage look options', () => {
  it('maps the 3D settings of a theme to Stage options', () => {
    const options = stageLookOptions(THEMES.workbench);
    expect(options).toMatchObject({ look: 'physical', outline: false, toneMapping: 'neutral', environment: 0.8 });
    expect(options.lights).toMatchObject({ hemisphere: 0.6, sun: 1.7, sunColor: 0xfff4e4 });
    expect(options.shadow).toEqual({ radius: 10, opacity: 0.28 });
  });

  it('withThree overrides one setting and keeps the registry entry unchanged', () => {
    const physicalInk = withThree(THEMES['ink-toon'], { look: 'physical' });
    expect(physicalInk.three.look).toBe('physical');
    expect(THEMES['ink-toon'].three.look).toBe('toon');
  });
});

describe('applyTheme', () => {
  it('sets CSS variables and data attributes on the root and the material look', () => {
    const root = fakeRoot();
    const theme = applyTheme('workbench', { root });
    expect(theme.id).toBe('workbench');
    expect(root.vars['--accent']).toBe('#efb23a');
    expect(root.vars['--page-art']).toBe('none');
    expect(root.dataset).toMatchObject({ theme: 'workbench', labels: 'chip', floor: 'mat' });
    expect(getLook()).toBe('physical');
  });

  it('applies the default theme for an unknown id and configures a stage', () => {
    const calls = [];
    const stage = { configureLook: (options) => calls.push(['look', options.look]), setFloor: (floor) => calls.push(['floor', floor]) };
    expect(applyTheme('nope', { stage }).id).toBe(DEFAULT_THEME);
    expect(calls).toEqual([['look', 'toon'], ['floor', null]]);
  });

  it('keeps metal physical in the toon + metal mix of the cutaway textbook', () => {
    applyTheme('cutaway-textbook');
    expect(material(0x888888, { kind: 'metal' }).isMeshPhysicalMaterial).toBe(true);
    expect(material(0x888888, { kind: 'plastic' }).isMeshToonMaterial).toBe(true);
  });
});

describe('procedural contours', () => {
  it('finds the crossing in one cell by linear interpolation', () => {
    // top-left, top-right / bottom-left, bottom-right; only bottom-right is above 0.5
    expect(contourSegments([0, 0, 0, 1], 2, 2, 0.5)).toEqual([[0.5, 1, 1, 0.5]]);
    expect(contourSegments([1, 1, 1, 1], 2, 2, 0.5)).toEqual([]);
  });

  it('makes deterministic noise in [0, 1]', () => {
    const a = valueNoise(16, 16, { seed: 3, scale: 8 });
    const b = valueNoise(16, 16, { seed: 3, scale: 8 });
    expect(Array.from(a)).toEqual(Array.from(b));
    expect(Math.min(...a)).toBeGreaterThanOrEqual(0);
    expect(Math.max(...a)).toBeLessThanOrEqual(1);
    expect(Array.from(valueNoise(16, 16, { seed: 4, scale: 8 }))).not.toEqual(Array.from(a));
  });
});
