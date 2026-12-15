// Themes this shell offers: the core theme (core themes.js) plus what only the tour needs: the fonts it bundles,
// a few token fixes, sheet-only tokens (`extra`, CSS variables) and the scene colours (render modes, mini views,
// bench, cutting mat, dimensions, target gizmo). The arm keeps its product colours in every theme.
import { cardOverPaper } from '@core/contrast.js';
import { cssVarName, getTheme } from '@core/themes.js';

/** Theme ids of the style picker, default first. */
export const TOUR_THEMES = ['drawing-sheet', 'dark-lab', 'workbench'];
export const DEFAULT_TOUR_THEME = 'drawing-sheet';

const MONO = { heading: 'JetBrains Mono', body: 'JetBrains Mono', mono: 'JetBrains Mono' };

const SHELL = {
  'drawing-sheet': {
    fonts: MONO,
    tokens: {},
    extra: {
      paper3: '#e2d9c2', faint: '#8a8a84', lineSoft: 'rgba(29, 36, 51, 0.16)', olive: '#6b7a3c', okText: '#55632c',
      camBg: '#24272c', glow: 'none', panelBlur: 'none', pctBlend: 'multiply',
    },
    scene: {
      ortho: 0xf2ecdc, bench: 0xd8c09a,
      mat: { color: '#46553a', edge: 0x3b4831, line: 'rgba(214,224,190,0.16)', major: 'rgba(214,224,190,0.42)', text: 'rgba(232,238,214,0.85)', mark: 'rgba(244,240,226,0.9)' },
      dims: { ink: '#1d2433', paper: 'rgba(242,236,220,0.92)' }, gizmoInk: 0x1d2433,
    },
  },
  'dark-lab': {
    fonts: MONO,
    // Dark sheet: rules and frame in light ink.
    tokens: { line: 'rgba(159, 180, 204, 0.42)', rule: '#9fb4cc' },
    extra: {
      paper3: '#1a212b', faint: '#7d8a9c', lineSoft: 'rgba(159, 180, 204, 0.14)', olive: '#a6c25a', okText: '#b5d46a',
      camBg: '#05070a', glow: '0 0 12px rgba(79, 216, 232, 0.55)', panelBlur: 'blur(12px) saturate(1.2)', pctBlend: 'normal',
    },
    scene: {
      ortho: 0x10151c, bench: 0x1c232d,
      mat: { color: '#111820', edge: 0x0b1015, line: 'rgba(79,216,232,0.12)', major: 'rgba(79,216,232,0.34)', text: 'rgba(127,230,242,0.8)', mark: 'rgba(127,230,242,0.9)' },
      dims: { ink: '#d6e2ee', paper: 'rgba(16,21,28,0.92)' }, gizmoInk: 0xd6e2ee,
    },
  },
  workbench: {
    fonts: { heading: 'Oswald', body: 'Barlow', mono: 'JetBrains Mono' },
    // Core workbench muted is 4.2:1 on the cream page: darker here.
    tokens: { muted: '#5f6272', onRail: '#5f6272' },
    extra: {
      paper3: '#ece4d2', faint: '#8a8c96', lineSoft: 'rgba(31, 43, 69, 0.1)', olive: '#2f6a55', okText: '#2f6a55',
      camBg: '#1f2b45', glow: 'none', panelBlur: 'none', pctBlend: 'multiply',
    },
    scene: {
      ortho: 0xfbf8f1, bench: 0xe2cfa8,
      mat: { color: '#2f6a55', edge: 0x28594a, line: 'rgba(225,242,232,0.22)', major: 'rgba(225,242,232,0.5)', text: 'rgba(235,246,239,0.8)', mark: 'rgba(250,247,236,0.92)' },
      dims: { ink: '#1f2b45', paper: 'rgba(251,248,241,0.92)' }, gizmoInk: 0x1f2b45,
    },
  },
};

/** Render-mode colours of a theme: core `three.modes` when the theme has them, else from its tokens. */
function modeColors(base, scene) {
  if (base.three.modes) return base.three.modes;
  const hex = (css) => Number.parseInt(css.slice(1), 16);
  return { paper: scene.ortho, ink: base.three.ink, accent: hex(base.tokens.accent), shadedInk: base.three.ink };
}

/** The theme the tour uses for `id` (unknown or not offered: the default). Pure. */
export function tourTheme(id) {
  const base = getTheme(TOUR_THEMES.includes(id) ? id : DEFAULT_TOUR_THEME);
  const shell = SHELL[base.id];
  return {
    ...base,
    fonts: shell.fonts,
    tokens: { ...base.tokens, ...shell.tokens },
    extra: shell.extra,
    scene: { ...base.scene, ...shell.scene, modes: modeColors(base, shell.scene) },
    floor: { kind: 'paper' }, // the bench is the floor
  };
}

/** { '--css-var': value } of the sheet-only tokens. Pure. */
export function extraCssVars(theme) {
  return Object.fromEntries(Object.entries(theme.extra).map(([key, value]) => [cssVarName(key), value]));
}

/** Shell text pairs for the contrast check (core contrast.js): status lines and warnings on a panel. */
export function shellTextPairs(theme) {
  const { tokens, extra } = theme;
  const card = cardOverPaper(tokens);
  return [
    ['status ok text on panel', extra.okText, tokens.card],
    ['danger text on panel', tokens.danger, tokens.card],
    ['ink on seg (on-ink on ink)', tokens.onInk, tokens.ink],
    ['ink on hover (accent soft)', tokens.ink, tokens.accentSoft, card],
  ];
}
