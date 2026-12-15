// Themes this shell offers: the core theme (core themes.js) plus what only the world needs: the fonts it bundles,
// a few token fixes, status pill colours and panel effects (`extra`, CSS variables), and the floor under the yard.
// The 3D colours are in src/three/palette.js (same ids). Change a theme here, not in style.css.
import { cardOverPaper } from '@core/contrast.js';
import { cssVarName, getTheme } from '@core/themes.js';

/** Theme ids of the style picker, default first. */
export const WORLD_THEMES = ['soft-toy', 'dark-lab', 'themed-map'];
export const DEFAULT_WORLD_THEME = 'soft-toy';

const SHELL = {
  'soft-toy': {
    fonts: { heading: 'Inter', body: 'Inter', mono: 'Inter' },
    tokens: {},
    extra: {
      green: '#15784a', greenSoft: '#e3f6ec', amber: '#8f5400', amberSoft: '#fff1d6', red: '#b3262c', redSoft: '#fde6e7',
      greySoft: '#eef0f5', field: '#ffffff', rowHover: '#f6f8ff', avatarBg: '#dfe6fd', hintBg: 'rgba(255, 255, 255, 0.82)',
      bar: '#2f5bea', barGreen: '#2fb36d', barAmber: '#f59e0b', barRed: '#e5484d',
      glow: 'none', panelBlur: 'none', tagShadow: '0 4px 10px rgba(47, 91, 234, 0.35)', onRed: '#ffffff', cardSolid: '#ffffff',
    },
    floor: { kind: 'paper' }, // the yard ground is part of the world model
  },
  'dark-lab': {
    fonts: { heading: 'Inter', body: 'Inter', mono: 'Inter' },
    tokens: {},
    extra: {
      green: '#4fd18b', greenSoft: 'rgba(79, 209, 139, 0.14)', amber: '#f2c14e', amberSoft: 'rgba(242, 193, 78, 0.14)',
      red: '#ff7b6e', redSoft: 'rgba(255, 107, 94, 0.16)', greySoft: 'rgba(140, 170, 200, 0.1)', field: 'rgba(255, 255, 255, 0.04)',
      rowHover: 'rgba(79, 216, 232, 0.07)', avatarBg: 'rgba(79, 216, 232, 0.16)', hintBg: 'rgba(11, 14, 19, 0.75)',
      bar: '#4fd8e8', barGreen: '#4fd18b', barAmber: '#f2c14e', barRed: '#ff6b5e',
      glow: '0 0 0 1px rgba(79, 216, 232, 0.35), 0 0 18px rgba(79, 216, 232, 0.35)', panelBlur: 'blur(14px) saturate(1.2)',
      tagShadow: '0 0 14px rgba(79, 216, 232, 0.6)', onRed: '#0b0e13', cardSolid: '#141922',
    },
    floor: { kind: 'paper' },
  },
  'themed-map': {
    fonts: { heading: 'Barlow Semi Condensed', body: 'Barlow', mono: 'Barlow' },
    // Core themed-map muted and white-on-orange are below 4.5:1 for 13 px text: darker values in this shell.
    tokens: { muted: '#5c6052', onRail: '#c9d3c1', accent: '#b8501a', accentSoft: '#fbe8da', accentText: '#9a4410' },
    extra: {
      green: '#3d6b48', greenSoft: '#e3eedc', amber: '#8a5a10', amberSoft: '#f6e6c4', red: '#a3301f', redSoft: '#f6dcd4',
      greySoft: '#ebe3cc', field: '#fbf8ef', rowHover: '#f3ecdb', avatarBg: '#e3e9dc', hintBg: 'rgba(248, 243, 230, 0.85)',
      bar: '#2d4a3a', barGreen: '#3d7a4f', barAmber: '#d9952a', barRed: '#b8382a',
      glow: 'none', panelBlur: 'none', tagShadow: '0 3px 8px rgba(36, 55, 44, 0.3)', onRed: '#ffffff', cardSolid: '#f8f3e6',
    },
    // Core topo floor under the yard (the yard ground hides). Small margin: the world is already wide; no props,
    // the yard has its own trees.
    floor: { ...getTheme('themed-map').floor, margin: 1.3, props: undefined },
  },
};

/** The theme the world uses for `id` (unknown or not offered: the default). Pure. */
export function worldTheme(id) {
  const base = getTheme(WORLD_THEMES.includes(id) ? id : DEFAULT_WORLD_THEME);
  const shell = SHELL[base.id];
  return { ...base, fonts: shell.fonts, tokens: { ...base.tokens, ...shell.tokens }, extra: shell.extra, floor: shell.floor };
}

/** { '--css-var': value } of the shell-only tokens. Pure. */
export function extraCssVars(theme) {
  return Object.fromEntries(Object.entries(theme.extra).map(([key, value]) => [cssVarName(key), value]));
}

/** Shell text pairs for the contrast check (core contrast.js): status pills and soft accents on a card. */
export function shellTextPairs(theme) {
  const { tokens, extra } = theme;
  const card = cardOverPaper(tokens);
  return [
    ['pill green', extra.green, extra.greenSoft, card],
    ['pill amber', extra.amber, extra.amberSoft, card],
    ['pill red', extra.red, extra.redSoft, card],
    ['pill grey (muted)', tokens.muted, extra.greySoft, card],
    ['pill blue (accent text on accent soft)', tokens.accentText, tokens.accentSoft, card],
    ['input text on field', tokens.ink, extra.field, card],
    ['alert badge', extra.onRed, extra.red, card],
    ['table header (muted on solid card)', tokens.muted, extra.cardSolid, card],
  ];
}
