import * as THREE from 'three';
import { applyRoomEnvironment, applyToneMapping } from './environment.js';
import { edgeMaterial, material, noOutline, setLook } from './materials.js';
import { createRandom } from './seededRandom.js';

// Themes: one look of a whole guide as data. A theme sets the page (CSS variables on :root), the fonts, the 3D
// look (materials, tone mapping, environment, lights, shadows, ink outline), the floor under the content and the
// label style. Shells pick a theme from their data (`GUIDE.theme`) or `?theme=<id>`, call applyTheme() before
// building parts, and rebuild their content when the user switches (materials are chosen when parts are built).
//
// Token keys are camelCase and map to CSS variables: paperGrid -> --paper-grid. Fonts map to --font-head,
// --font and --font-mono. Shells bundle the font files (@fontsource) for the themes they offer.

/** Theme used when none or an unknown one is asked for. */
export const DEFAULT_THEME = 'ink-toon';

/** Label styles a theme can ask for; shells style `[data-labels="<style>"]`. */
export const LABEL_STYLES = ['chip', 'boxed-caps', 'tag'];

/** Floor kinds createFloor() builds. 'paper' = no 3D floor (the page shows through the transparent canvas). */
export const FLOOR_KINDS = ['paper', 'mat', 'grid', 'topo', 'plain'];

const FONT_FALLBACK = {
  heading: 'system-ui, sans-serif',
  body: 'system-ui, sans-serif',
  mono: 'ui-monospace, monospace',
};

/** Every theme defines every one of these tokens (checked by the core tests). */
export const TOKEN_KEYS = [
  'paper', 'paperGrid', 'gridSize', 'card', 'line', 'rule', 'ink', 'onInk', 'muted',
  'accent', 'accentSoft', 'onAccent', 'accentText', 'chip', 'onChip', 'rail', 'onRail',
  'viewportBg', 'viewportGrid', 'viewportLine', 'info', 'ok', 'warn', 'danger',
  'codeBg', 'consoleBg', 'consoleInk', 'backdrop', 'radius', 'radiusSmall', 'shadow',
];

const theme = (data) => data;

/**
 * Registry. Colours are starting points; a project copies a theme and changes it per brand.
 * three.physicalKinds: material kinds that stay physical in the toon look (toon + metal mix).
 */
export const THEMES = {
  'ink-toon': theme({
    id: 'ink-toon',
    short: 'Ink toon', // picker label
    name: 'Ink toon',
    description: 'Paper with a faint grid, navy ink, one orange accent; toon shading with ink outlines.',
    tokens: {
      paper: '#f8f1e6', paperGrid: 'rgba(29, 42, 68, 0.045)', gridSize: '24px', card: '#fffdf8', line: '#e7dbc7',
      rule: 'transparent', ink: '#1d2a44', onInk: '#ffffff', muted: '#63676f',
      accent: '#f2711c', accentSoft: '#fde3cf', onAccent: '#1d2a44', accentText: '#9a3d06',
      chip: '#1d2a44', onChip: '#ffffff', rail: 'transparent', onRail: '#63676f',
      viewportBg: 'transparent', viewportGrid: 'transparent', viewportLine: '#e7dbc7',
      info: '#2350b0', ok: '#2f9e4f', warn: '#c08a00', danger: '#c62828',
      codeBg: '#fffaf2', consoleBg: '#1d2433', consoleInk: '#d9e1ee', backdrop: 'rgba(29, 36, 51, 0.35)',
      radius: '10px', radiusSmall: '8px', shadow: '0 1px 0 rgba(29, 42, 68, 0.04), 0 6px 18px rgba(29, 42, 68, 0.06)',
    },
    fonts: { heading: 'Barlow Semi Condensed', body: 'Barlow', mono: 'JetBrains Mono' },
    three: {
      look: 'toon', outline: true, toneMapping: 'none', exposure: 1, environment: 0, ink: 0x1d2433,
      hemi: { sky: 0xffffff, ground: 0xeadfcd, intensity: 1.4 }, key: { color: 0xffffff, intensity: 2.0 },
      shadow: { radius: 6, opacity: 0.13 }, physicalKinds: [],
    },
    floor: { kind: 'paper' },
    labels: 'chip',
    callouts: ['#f2711c', '#3a77c9', '#2f9e4f', '#8e5bd0', '#d23c3c', '#c08a00'],
    scene: {},
  }),

  workbench: theme({
    id: 'workbench',
    short: 'Workbench', // picker label
    name: 'Workbench',
    description: 'Cream page, white cards, amber current step; studio materials on a green cutting mat.',
    tokens: {
      paper: '#f4eee0', paperGrid: 'rgba(31, 43, 69, 0.04)', gridSize: '32px', card: '#ffffff', line: '#e6dcc8',
      rule: 'transparent', ink: '#1f2b45', onInk: '#ffffff', muted: '#62657a',
      accent: '#efb23a', accentSoft: '#fcefcf', onAccent: '#1f2b45', accentText: '#865500',
      chip: '#1f2b45', onChip: '#ffffff', rail: 'transparent', onRail: '#62657a',
      viewportBg: '#fbf8f1', viewportGrid: 'rgba(31, 43, 69, 0.06)', viewportLine: '#e6dcc8',
      info: '#2c5fb8', ok: '#2f9e4f', warn: '#c98a00', danger: '#c62828',
      codeBg: '#fbf7ee', consoleBg: '#1f2b45', consoleInk: '#dde4f0', backdrop: 'rgba(31, 43, 69, 0.35)',
      radius: '16px', radiusSmall: '10px', shadow: '0 1px 0 rgba(31, 43, 69, 0.04), 0 8px 24px rgba(31, 43, 69, 0.08)',
    },
    fonts: { heading: 'Oswald', body: 'Barlow', mono: 'JetBrains Mono' },
    three: {
      look: 'physical', outline: false, toneMapping: 'neutral', exposure: 1.05, environment: 0.8, ink: 0x1f2b45,
      hemi: { sky: 0xffffff, ground: 0xd9e6dc, intensity: 0.6 }, key: { color: 0xfff4e4, intensity: 1.7 },
      shadow: { radius: 10, opacity: 0.28 }, physicalKinds: [],
    },
    floor: {
      kind: 'mat', color: '#2f6a55', edge: '#28594a', line: 'rgba(225, 242, 232, 0.22)', major: 'rgba(225, 242, 232, 0.5)',
      text: 'rgba(235, 246, 239, 0.75)', cell: 10, majorEvery: 5, guide: true, margin: 3.2,
    },
    labels: 'chip',
    callouts: ['#e09a12', '#2c5fb8', '#2f9e4f', '#8e5bd0', '#d23c3c', '#1f2b45'],
    scene: {},
  }),

  'cutaway-textbook': theme({
    id: 'cutaway-textbook',
    short: 'Textbook', // picker label
    name: 'Cutaway textbook',
    description: 'Cream grid, white cards, red accent and rule; toon parts with real metal, section cuts, boxed-caps labels.',
    tokens: {
      paper: '#f6efe3', paperGrid: 'rgba(160, 60, 45, 0.05)', gridSize: '22px', card: '#fffaf3', line: '#ead6c8',
      rule: '#b03a2e', ink: '#2a2622', onInk: '#ffffff', muted: '#756c64',
      accent: '#b03a2e', accentSoft: '#f6dcd5', onAccent: '#ffffff', accentText: '#8f2a20',
      chip: '#2a2622', onChip: '#ffffff', rail: 'transparent', onRail: '#756c64',
      viewportBg: '#f9f2e6', viewportGrid: 'rgba(160, 60, 45, 0.06)', viewportLine: '#e3c4b8',
      info: '#34588f', ok: '#3c8a4a', warn: '#b7811a', danger: '#9c1f1f',
      codeBg: '#fbf5ea', consoleBg: '#2a2622', consoleInk: '#efe6da', backdrop: 'rgba(42, 38, 34, 0.35)',
      radius: '8px', radiusSmall: '5px', shadow: '0 1px 0 rgba(42, 38, 34, 0.04), 0 4px 14px rgba(42, 38, 34, 0.06)',
    },
    fonts: { heading: 'Oswald', body: 'Barlow', mono: 'JetBrains Mono' },
    three: {
      look: 'toon', outline: true, toneMapping: 'none', exposure: 1, environment: 0.7, ink: 0x2a2622,
      hemi: { sky: 0xfffaf0, ground: 0xe8d9c4, intensity: 1.35 }, key: { color: 0xffffff, intensity: 2.1 },
      shadow: { radius: 8, opacity: 0.16 }, physicalKinds: ['metal', 'gold'], capColor: 0x8c8178,
    },
    floor: {
      kind: 'grid', color: '#f1e6d4', line: 'rgba(160, 60, 45, 0.12)', major: 'rgba(160, 60, 45, 0.22)',
      cell: 5, majorEvery: 5, margin: 6,
    },
    labels: 'boxed-caps',
    callouts: ['#2a2622', '#2a2622', '#2a2622', '#2a2622', '#2a2622', '#2a2622'],
    scene: { sections: true },
  }),

  'themed-map': theme({
    id: 'themed-map',
    short: 'Map', // picker label
    name: 'Themed map',
    description: 'Parchment with topographic contours, forest-green rail and tags, orange current step, pines at the edge.',
    tokens: {
      paper: '#efe7d2', paperGrid: 'transparent', gridSize: '24px', card: '#f8f3e6', line: '#ddd2b8',
      rule: 'transparent', ink: '#24372c', onInk: '#f8f3e6', muted: '#5c6052',
      accent: '#bd561b', accentSoft: '#f8dcc6', onAccent: '#ffffff', accentText: '#974512',
      chip: '#2d4a3a', onChip: '#f3eedf', rail: '#24392d', onRail: '#c9d3c1',
      viewportBg: 'transparent', viewportGrid: 'transparent', viewportLine: 'transparent',
      info: '#3b6a8c', ok: '#3d7a4f', warn: '#b8860b', danger: '#b8382a',
      codeBg: '#f6f0e0', consoleBg: '#24372c', consoleInk: '#e5e9dc', backdrop: 'rgba(36, 55, 44, 0.35)',
      radius: '10px', radiusSmall: '7px', shadow: '0 1px 0 rgba(36, 55, 44, 0.04), 0 6px 18px rgba(36, 55, 44, 0.07)',
    },
    fonts: { heading: 'Barlow Semi Condensed', body: 'Barlow', mono: 'JetBrains Mono' },
    three: {
      look: 'toon', outline: true, toneMapping: 'none', exposure: 1, environment: 0, ink: 0x2b2a22,
      hemi: { sky: 0xfff8e8, ground: 0xd9cfae, intensity: 1.45 }, key: { color: 0xfff1d6, intensity: 1.9 },
      shadow: { radius: 7, opacity: 0.16 }, physicalKinds: [],
    },
    floor: {
      kind: 'topo', color: '#ece2c8', line: 'rgba(125, 108, 70, 0.32)', major: 'rgba(125, 108, 70, 0.55)', seed: 7,
      margin: 9, props: { pines: 9, rocks: 6, pine: 0x3f6b4c, trunk: 0x6b4a2f, rock: 0xa39d8e },
    },
    labels: 'tag',
    callouts: ['#2d4a3a', '#bd561b', '#3b6a8c', '#8a5a2b', '#b8382a', '#5b7a3a'],
    scene: {},
  }),

  // Wired in the world shell (soft-toy, dark-lab, themed-map) and the tour shell (drawing-sheet, dark-lab, workbench).
  'soft-toy': theme({
    id: 'soft-toy',
    short: 'Soft toy', // picker label
    name: 'Soft toy world',
    description: 'Light mode, white rounded cards, one royal blue; flat colours with soft shadows on a white ground.',
    tokens: {
      paper: '#eef0f8', paperGrid: 'transparent', gridSize: '24px', card: '#ffffff', line: '#e4e7f1',
      rule: 'transparent', ink: '#1d2433', onInk: '#ffffff', muted: '#5f6880',
      accent: '#2f5bea', accentSoft: '#e6ecfe', onAccent: '#ffffff', accentText: '#2f5bea',
      chip: '#2f5bea', onChip: '#ffffff', rail: '#ffffff', onRail: '#5f6880',
      viewportBg: 'transparent', viewportGrid: 'transparent', viewportLine: 'transparent',
      info: '#2f5bea', ok: '#1f9d5c', warn: '#b86e00', danger: '#d33a3f',
      codeBg: '#f6f8fc', consoleBg: '#1d2433', consoleInk: '#dfe5f2', backdrop: 'rgba(29, 36, 51, 0.25)',
      radius: '16px', radiusSmall: '12px', shadow: '0 10px 30px rgba(31, 41, 80, 0.1), 0 2px 6px rgba(31, 41, 80, 0.06)',
    },
    fonts: { heading: 'Inter', body: 'Inter', mono: 'Inter' },
    three: {
      look: 'physical', outline: false, toneMapping: 'neutral', exposure: 1, environment: 0.5, ink: 0x1d2433,
      hemi: { sky: 0xffffff, ground: 0xdfe3f3, intensity: 1.05 }, key: { color: 0xffffff, intensity: 1.75 },
      shadow: { radius: 5, opacity: 0.14 }, physicalKinds: [],
    },
    floor: { kind: 'plain', color: '#ffffff', margin: 8 },
    labels: 'tag',
    callouts: ['#2f5bea', '#1f9d5c', '#e0a325', '#d33a3f', '#8b5cf6', '#1d2433'],
    scene: {},
  }),

  'drawing-sheet': theme({
    id: 'drawing-sheet',
    short: 'Sheet', // picker label
    name: 'Drawing sheet',
    description: 'Beige paper, square corners, 1 px rules, mono uppercase, one orange accent; line render modes.',
    tokens: {
      paper: '#ebe4d2', paperGrid: 'rgba(29, 36, 51, 0.16)', gridSize: '40px', card: '#f2ecdc', line: 'rgba(29, 36, 51, 0.55)',
      rule: '#1d2433', ink: '#1d2433', onInk: '#f2ecdc', muted: '#555a60',
      accent: '#e2662a', accentSoft: 'rgba(226, 102, 42, 0.14)', onAccent: '#1d2433', accentText: '#a8461a',
      chip: '#1d2433', onChip: '#f2ecdc', rail: 'transparent', onRail: '#555a60',
      viewportBg: 'transparent', viewportGrid: 'transparent', viewportLine: '#1d2433',
      info: '#6b7a3c', ok: '#55632c', warn: '#9a6a10', danger: '#b3261e',
      codeBg: '#f2ecdc', consoleBg: '#1d2433', consoleInk: '#ebe4d2', backdrop: 'rgba(235, 228, 210, 0.82)',
      radius: '0px', radiusSmall: '0px', shadow: 'none',
    },
    fonts: { heading: 'JetBrains Mono', body: 'JetBrains Mono', mono: 'JetBrains Mono' },
    three: {
      look: 'physical', outline: false, toneMapping: 'neutral', exposure: 1, environment: 0.75, ink: 0x1d2433,
      hemi: { sky: 0xffffff, ground: 0xeadfcd, intensity: 0.55 }, key: { color: 0xffffff, intensity: 1.6 },
      shadow: { radius: 6, opacity: 0.13 }, physicalKinds: [],
      modes: { paper: 0xf2ecdc, ink: 0x1d2433, accent: 0xe2662a, shadedInk: 0x1d2433 },
    },
    floor: { kind: 'paper' },
    labels: 'boxed-caps',
    callouts: ['#1d2433', '#e2662a', '#6b7a3c', '#1d2433', '#e2662a', '#6b7a3c'],
    scene: {},
  }),

  'dark-lab': theme({
    id: 'dark-lab',
    short: 'Dark lab', // picker label
    name: 'Dark lab',
    description: 'Near-black page, glass panels, one cyan glow; physical materials under a cinematic key light.',
    tokens: {
      paper: '#0b0e13', paperGrid: 'rgba(120, 200, 255, 0.05)', gridSize: '40px', card: 'rgba(20, 25, 34, 0.88)',
      line: 'rgba(140, 170, 200, 0.22)', rule: '#9fb4cc', ink: '#e6edf5', onInk: '#0b0e13', muted: '#93a0b2',
      accent: '#4fd8e8', accentSoft: 'rgba(79, 216, 232, 0.16)', onAccent: '#071216', accentText: '#7fe6f2',
      chip: '#4fd8e8', onChip: '#071216', rail: 'rgba(11, 14, 19, 0.9)', onRail: '#93a0b2',
      viewportBg: 'transparent', viewportGrid: 'transparent', viewportLine: 'transparent',
      info: '#7aa7ff', ok: '#4fd18b', warn: '#f2c14e', danger: '#ff7b6e',
      codeBg: '#11151c', consoleBg: '#06080b', consoleInk: '#c9d4e3', backdrop: 'rgba(0, 0, 0, 0.6)',
      radius: '14px', radiusSmall: '10px', shadow: '0 10px 40px rgba(0, 0, 0, 0.5)',
    },
    fonts: { heading: 'Inter', body: 'Inter', mono: 'JetBrains Mono' },
    three: {
      look: 'physical', outline: false, toneMapping: 'aces', exposure: 1.15, environment: 0.45, ink: 0x9fb4cc,
      hemi: { sky: 0x9fb8d8, ground: 0x0b0e13, intensity: 0.35 }, key: { color: 0xdfefff, intensity: 2.6 },
      shadow: { radius: 8, opacity: 0.35 }, physicalKinds: [],
      modes: { paper: 0x10151c, ink: 0xd6e2ee, accent: 0x4fd8e8, shadedInk: 0x9fb4cc },
    },
    floor: { kind: 'plain', color: '#11161e', margin: 8 },
    labels: 'tag',
    callouts: ['#4fd8e8', '#7aa7ff', '#4fd18b', '#f2c14e', '#ff7b6e', '#c48bff'],
    scene: {},
  }),
};

/** Ids of every registered theme. */
export function themeIds() {
  return Object.keys(THEMES);
}

/** Theme by id; an unknown or empty id gives the default theme. Pure. */
export function getTheme(id) {
  return THEMES[id] ?? THEMES[DEFAULT_THEME];
}

/**
 * Theme id from `?theme=<id>` in `search`, or `fallback` when the parameter is missing, unknown or not in
 * `allowed` (the ids a shell offers). Pure when `search` is given.
 */
export function readThemeParam(search = globalThis.location?.search ?? '', fallback = DEFAULT_THEME, allowed = themeIds()) {
  const id = new URLSearchParams(search).get('theme');
  if (id && THEMES[id] && allowed.includes(id)) return id;
  return THEMES[fallback] ? fallback : DEFAULT_THEME;
}

/** CSS variable name of a token key: paperGrid -> --paper-grid. Pure. */
export function cssVarName(key) {
  return `--${key.replace(/[A-Z]/g, (letter) => `-${letter.toLowerCase()}`)}`;
}

/** CSS font stack: quoted family + generic fallbacks for 'heading' | 'body' | 'mono'. Pure. */
export function fontStack(family, kind = 'body') {
  return `'${family}', ${FONT_FALLBACK[kind] ?? FONT_FALLBACK.body}`;
}

/** { '--css-var': value } for a theme: every token plus --font-head, --font, --font-mono. Pure. */
export function themeCssVars(theme) {
  const vars = {};
  for (const [key, value] of Object.entries(theme.tokens)) vars[cssVarName(key)] = String(value);
  vars['--font-head'] = fontStack(theme.fonts.heading, 'heading');
  vars['--font'] = fontStack(theme.fonts.body, 'body');
  vars['--font-mono'] = fontStack(theme.fonts.mono, 'mono');
  return vars;
}

/** Stage options of a theme (Stage constructor or stage.configureLook). Pure. */
export function stageLookOptions(theme) {
  const t = theme.three;
  return {
    look: t.look,
    outline: t.outline,
    outlineColor: t.ink,
    toneMapping: t.toneMapping,
    exposure: t.exposure,
    environment: t.environment,
    lights: {
      hemisphere: t.hemi.intensity, sun: t.key.intensity,
      sky: t.hemi.sky, ground: t.hemi.ground, sunColor: t.key.color,
    },
    shadow: { ...t.shadow },
  };
}

/** Copy of a theme with some 3D settings replaced, e.g. `withThree(theme, { look: 'physical' })` for `?look=`. Pure. */
export function withThree(theme, three) {
  return { ...theme, three: { ...theme.three, ...three } };
}

/**
 * Apply a theme (object or id): CSS variables and `data-theme` / `data-labels` / `data-floor` on `root`, the
 * material look (call before building parts), ink edge colour and, with `stage`, the stage look and floor.
 * Without a stage, `renderer` (+ `scene`) get tone mapping and environment. Returns the theme.
 */
export function applyTheme(themeOrId, { root, stage, renderer, scene, floor = true } = {}) {
  const theme = typeof themeOrId === 'string' || !themeOrId ? getTheme(themeOrId) : themeOrId;
  if (root) {
    for (const [name, value] of Object.entries(themeCssVars(theme))) root.style.setProperty(name, value);
    root.dataset.theme = theme.id;
    root.dataset.labels = theme.labels;
    root.dataset.floor = theme.floor.kind;
    const art = theme.floor.kind === 'topo' && globalThis.document ? `url(${topoPageArt(theme.floor)})` : 'none';
    root.style.setProperty('--page-art', art);
  }
  setLook(theme.three.look, { physicalKinds: theme.three.physicalKinds ?? [] });
  edgeMaterial.color.set(theme.three.ink);
  const look = stageLookOptions(theme);
  if (stage) {
    stage.configureLook(look);
    if (floor) stage.setFloor(createFloor(theme.floor));
  } else if (renderer) {
    applyToneMapping(renderer, look.toneMapping, look.exposure);
    if (scene) {
      if (look.environment > 0) applyRoomEnvironment(renderer, scene, { intensity: look.environment });
      else scene.environment = null;
    }
  }
  return theme;
}

// ---------------------------------------------------------------------------------------------------------------
// Procedural map: value noise + marching squares (pure), drawn on a canvas for the topo floor and page art.

/** Smooth value noise in [0, 1] on a cols x rows grid (row-major Float32Array). Deterministic per seed. Pure. */
export function valueNoise(cols, rows, { seed = 1, scale = 24, octaves = 4 } = {}) {
  const random = createRandom(seed);
  const out = new Float32Array(cols * rows);
  let amplitude = 1;
  let total = 0;
  for (let octave = 0; octave < octaves; octave += 1) {
    const cell = scale / 2 ** octave;
    const lw = Math.ceil(cols / cell) + 2;
    const lh = Math.ceil(rows / cell) + 2;
    const lattice = Float32Array.from({ length: lw * lh }, () => random.next());
    for (let y = 0; y < rows; y += 1) {
      for (let x = 0; x < cols; x += 1) {
        const gx = x / cell;
        const gy = y / cell;
        const ix = Math.floor(gx);
        const iy = Math.floor(gy);
        const sx = (gx - ix) ** 2 * (3 - 2 * (gx - ix));
        const sy = (gy - iy) ** 2 * (3 - 2 * (gy - iy));
        const at = (i, j) => lattice[j * lw + i];
        const top = at(ix, iy) + (at(ix + 1, iy) - at(ix, iy)) * sx;
        const bottom = at(ix, iy + 1) + (at(ix + 1, iy + 1) - at(ix, iy + 1)) * sx;
        out[y * cols + x] += (top + (bottom - top) * sy) * amplitude;
      }
    }
    total += amplitude;
    amplitude *= 0.5;
  }
  for (let i = 0; i < out.length; i += 1) out[i] /= total;
  return out;
}

// Marching squares. Corner bits: top-left 8, top-right 4, bottom-right 2, bottom-left 1 (value above level).
const CASES = [[], [['l', 'b']], [['b', 'r']], [['l', 'r']], [['t', 'r']], [['t', 'r'], ['l', 'b']], [['t', 'b']], [['l', 't']],
  [['l', 't']], [['t', 'b']], [['l', 't'], ['b', 'r']], [['t', 'r']], [['l', 'r']], [['b', 'r']], [['l', 'b']], []];

/** Contour line segments [x1, y1, x2, y2] (grid units) where `values` crosses `level`. Pure. */
export function contourSegments(values, cols, rows, level) {
  const segments = [];
  const v = (x, y) => values[y * cols + x];
  const t = (a, b) => (a === b ? 0.5 : (level - a) / (b - a));
  for (let y = 0; y < rows - 1; y += 1) {
    for (let x = 0; x < cols - 1; x += 1) {
      const tl = v(x, y);
      const tr = v(x + 1, y);
      const br = v(x + 1, y + 1);
      const bl = v(x, y + 1);
      const index = (tl > level ? 8 : 0) | (tr > level ? 4 : 0) | (br > level ? 2 : 0) | (bl > level ? 1 : 0);
      if (index === 0 || index === 15) continue;
      const edge = {
        t: () => [x + t(tl, tr), y],
        r: () => [x + 1, y + t(tr, br)],
        b: () => [x + t(bl, br), y + 1],
        l: () => [x, y + t(tl, bl)],
      };
      for (const [from, to] of CASES[index]) segments.push([...edge[from](), ...edge[to]()]);
    }
  }
  return segments;
}

function makeCanvas(width, height) {
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  return canvas;
}

/** Draw topographic contours of a seeded field over a canvas (index contour every 5th level). */
function drawContours(context, size, { line, major, seed = 7 }, lineScale = 1) {
  const cols = 120;
  const field = valueNoise(cols, cols, { seed, scale: 40, octaves: 4 });
  const cell = size / (cols - 1);
  for (let index = 1; index < 24; index += 1) {
    const level = 0.2 + index * 0.025;
    const segments = contourSegments(field, cols, cols, level);
    context.strokeStyle = index % 5 === 0 ? major : line;
    context.lineWidth = (index % 5 === 0 ? 2.4 : 1.3) * lineScale;
    context.beginPath();
    for (const [x1, y1, x2, y2] of segments) {
      context.moveTo(x1 * cell, y1 * cell);
      context.lineTo(x2 * cell, y2 * cell);
    }
    context.stroke();
  }
}

const pageArtCache = new Map();

/** Data URL of a soft contour pattern for the page background (themed map). Browser only. */
export function topoPageArt(floor) {
  const key = `${floor.seed}:${floor.line}`;
  if (!pageArtCache.has(key)) {
    const canvas = makeCanvas(1200, 1200);
    const context = canvas.getContext('2d');
    context.globalAlpha = 0.55;
    drawContours(context, 1200, { ...floor, seed: (floor.seed ?? 7) + 11 }, 1);
    pageArtCache.set(key, canvas.toDataURL('image/png'));
  }
  return pageArtCache.get(key);
}

// ---------------------------------------------------------------------------------------------------------------
// Floors: a plane (and props) under the content, re-fitted by Stage for every content (stage.setFloor).

const roundUp = (value, step) => Math.ceil(value / step) * step;

function texturedPlane(canvas) {
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), noOutline(new THREE.MeshBasicMaterial({
    map: texture, transparent: true, depthWrite: true, toneMapped: false,
  })));
  plane.rotation.x = -Math.PI / 2;
  plane.raycast = () => {};
  plane.renderOrder = -1;
  return plane;
}

function fadeEdges(context, size, inner = 0.55) {
  const gradient = context.createRadialGradient(size / 2, size / 2, size * inner * 0.5, size / 2, size / 2, size / 2);
  gradient.addColorStop(0, 'rgba(0,0,0,1)');
  gradient.addColorStop(1, 'rgba(0,0,0,0)');
  context.globalCompositeOperation = 'destination-in';
  context.fillStyle = gradient;
  context.fillRect(0, 0, size, size);
  context.globalCompositeOperation = 'source-over';
}

/** Cutting mat canvas: rounded green sheet, grid, ruler numbers (cm) on two edges, 45° guide lines. */
function matCanvas(floor, width, depth) {
  const scale = Math.min(6, 4096 / Math.max(width, depth));
  const canvas = makeCanvas(Math.round(width * scale), Math.round(depth * scale));
  const context = canvas.getContext('2d');
  const mm = (value) => value * scale;
  const border = 12;
  context.fillStyle = floor.edge;
  context.beginPath();
  context.roundRect(0, 0, canvas.width, canvas.height, mm(8));
  context.fill();
  context.fillStyle = floor.color;
  context.fillRect(mm(border - 2), mm(border - 2), mm(width - 2 * border + 4), mm(depth - 2 * border + 4));
  const cell = floor.cell;
  for (let x = border, i = 0; x <= width - border + 1e-6; x += cell, i += 1) {
    context.strokeStyle = i % floor.majorEvery === 0 ? floor.major : floor.line;
    context.lineWidth = i % floor.majorEvery === 0 ? 1.6 * scale * 0.3 : scale * 0.22;
    context.beginPath();
    context.moveTo(mm(x), mm(border));
    context.lineTo(mm(x), mm(depth - border));
    context.stroke();
  }
  for (let y = border, i = 0; y <= depth - border + 1e-6; y += cell, i += 1) {
    context.strokeStyle = i % floor.majorEvery === 0 ? floor.major : floor.line;
    context.lineWidth = i % floor.majorEvery === 0 ? 1.6 * scale * 0.3 : scale * 0.22;
    context.beginPath();
    context.moveTo(mm(border), mm(y));
    context.lineTo(mm(width - border), mm(y));
    context.stroke();
  }
  if (floor.guide) {
    context.strokeStyle = floor.major;
    context.lineWidth = scale * 0.35;
    context.setLineDash([mm(4), mm(3)]);
    const reach = Math.min(width, depth) - 2 * border;
    for (const [x0, y0, dx] of [[border, depth - border, 1], [width - border, depth - border, -1]]) {
      context.beginPath();
      context.moveTo(mm(x0), mm(y0));
      context.lineTo(mm(x0 + dx * reach), mm(y0 - reach));
      context.stroke();
    }
    context.setLineDash([]);
  }
  context.fillStyle = floor.text;
  context.font = `600 ${mm(4.2)}px 'JetBrains Mono', monospace`;
  context.textAlign = 'center';
  context.textBaseline = 'middle';
  for (let x = border, i = 0; x <= width - border + 1e-6; x += cell * floor.majorEvery, i += 1) {
    context.fillText(String((i * cell * floor.majorEvery) / 10), mm(x), mm(border / 2));
  }
  context.textAlign = 'center';
  for (let y = border, i = 0; y <= depth - border + 1e-6; y += cell * floor.majorEvery, i += 1) {
    context.fillText(String((i * cell * floor.majorEvery) / 10), mm(border / 2), mm(y));
  }
  return canvas;
}

/** Grid floor canvas: cream sheet, fine grid in mm with major lines, faded toward the edge. */
function gridCanvas(floor, size) {
  const pixels = 2048;
  const canvas = makeCanvas(pixels, pixels);
  const context = canvas.getContext('2d');
  const scale = pixels / size;
  context.fillStyle = floor.color;
  context.fillRect(0, 0, pixels, pixels);
  const lines = Math.round(size / floor.cell);
  for (let i = 0; i <= lines; i += 1) {
    const at = i * floor.cell * scale;
    const isMajor = i % floor.majorEvery === 0;
    context.strokeStyle = isMajor ? floor.major : floor.line;
    context.lineWidth = isMajor ? 2 : 1;
    context.beginPath();
    context.moveTo(at, 0); context.lineTo(at, pixels);
    context.moveTo(0, at); context.lineTo(pixels, at);
    context.stroke();
  }
  fadeEdges(context, pixels);
  return canvas;
}

function topoCanvas(floor) {
  const pixels = 2048;
  const canvas = makeCanvas(pixels, pixels);
  const context = canvas.getContext('2d');
  context.fillStyle = floor.color;
  context.fillRect(0, 0, pixels, pixels);
  drawContours(context, pixels, floor, 1.6);
  fadeEdges(context, pixels, 0.6);
  return canvas;
}

function plainCanvas(floor) {
  const pixels = 512;
  const canvas = makeCanvas(pixels, pixels);
  const context = canvas.getContext('2d');
  context.fillStyle = floor.color;
  context.fillRect(0, 0, pixels, pixels);
  fadeEdges(context, pixels, 0.5);
  return canvas;
}

/** Low-poly pine (stacked cones on a trunk) and faceted rock, unit size; materials follow the current look. */
function pine(props) {
  const group = new THREE.Group();
  const trunk = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.08, 0.3, 6), material(props.trunk, { kind: 'wood' }));
  trunk.position.y = 0.15;
  group.add(trunk);
  [[0.42, 0.55, 0.45], [0.34, 0.45, 0.75], [0.24, 0.38, 1.02]].forEach(([radius, height, y]) => {
    const cone = new THREE.Mesh(new THREE.ConeGeometry(radius, height, 7), material(props.pine, { kind: 'matte' }));
    cone.position.y = y;
    group.add(cone);
  });
  return group;
}

function rock(props, random) {
  const geometry = new THREE.IcosahedronGeometry(0.5, 0);
  const position = geometry.attributes.position;
  for (let i = 0; i < position.count; i += 1) position.setXYZ(i, position.getX(i) * random.range(0.8, 1.2), position.getY(i) * random.range(0.45, 0.7), position.getZ(i) * random.range(0.8, 1.2));
  geometry.computeVertexNormals();
  const mesh = new THREE.Mesh(geometry, material(props.rock, { kind: 'matte' }));
  mesh.material.flatShading = true;
  return mesh;
}

function propRing(props, seed) {
  const random = createRandom(seed);
  const group = new THREE.Group();
  const items = [];
  const total = props.pines + props.rocks;
  for (let i = 0; i < total; i += 1) {
    const isPine = i < props.pines;
    const object = isPine ? pine(props) : rock(props, random);
    // Two arcs left and right of the view direction (70°..160° off the camera), so props stand at the scene
    // edge and never between the camera and the content, nor right behind it under the top callouts.
    const side = i % 2 === 0 ? 1 : -1;
    const angle = side * THREE.MathUtils.degToRad(random.range(70, 160));
    items.push({ object, angle, distance: random.range(1.2, 1.75), size: isPine ? random.range(0.15, 0.24) : random.range(0.07, 0.12), turn: random.range(0, Math.PI * 2) });
    object.traverse((child) => {
      if (child.isMesh) { child.castShadow = true; child.receiveShadow = true; child.raycast = () => {}; }
    });
    group.add(object);
  }
  return {
    group,
    fit(sphere, groundY, azimuth = THREE.MathUtils.degToRad(-32)) {
      for (const item of items) {
        const r = sphere.radius * item.distance;
        const angle = azimuth + item.angle;
        item.object.position.set(sphere.center.x + Math.sin(angle) * r, groundY, sphere.center.z + Math.cos(angle) * r);
        item.object.scale.setScalar(sphere.radius * item.size);
        item.object.rotation.y = item.turn;
      }
    },
  };
}

/**
 * Floor object for a theme floor spec, or null for 'paper'. The group has `userData.fit(sphere, groundY, azimuth)`,
 * which Stage calls for every content (size and place under it; azimuth of the home view in radians), and
 * `userData.dispose()`. Browser only.
 */
export function createFloor(floor) {
  if (!floor || floor.kind === 'paper' || !FLOOR_KINDS.includes(floor.kind)) return null;
  const group = new THREE.Group();
  group.name = `floor:${floor.kind}`;
  const textures = new Map();
  let plane = null;
  const setCanvas = (key, draw) => {
    if (!textures.has(key)) textures.set(key, draw());
    const canvas = textures.get(key);
    if (!plane) {
      plane = texturedPlane(canvas);
      group.add(plane);
    } else if (plane.material.map.image !== canvas) {
      plane.material.map.dispose();
      plane.material.map = new THREE.CanvasTexture(canvas);
      plane.material.map.colorSpace = THREE.SRGBColorSpace;
      plane.material.map.anisotropy = 8;
      plane.material.needsUpdate = true;
    }
  };
  const ring = floor.props ? propRing(floor.props, floor.seed ?? 7) : null;
  if (ring) group.add(ring.group);

  group.userData.fit = (sphere, groundY, azimuth) => {
    const radius = Math.max(sphere.radius, 1);
    const y = groundY - Math.max(0.02, radius * 0.002);
    if (floor.kind === 'mat') {
      const width = roundUp(Math.max(radius * floor.margin, 150), 50);
      const depth = roundUp(width * 0.7, 50);
      setCanvas(`${width}x${depth}`, () => matCanvas(floor, width, depth));
      plane.scale.set(width, depth, 1);
    } else {
      const size = floor.kind === 'grid' ? roundUp(radius * floor.margin, floor.cell * floor.majorEvery * 4) : radius * (floor.margin ?? 8);
      const draw = { grid: () => gridCanvas(floor, size), topo: () => topoCanvas(floor), plain: () => plainCanvas(floor) }[floor.kind];
      setCanvas(floor.kind === 'grid' ? `grid:${size}` : floor.kind, draw);
      plane.scale.set(size, size, 1);
    }
    plane.position.set(sphere.center.x, y, sphere.center.z);
    ring?.fit(sphere, groundY, azimuth);
  };
  group.userData.dispose = () => {
    plane?.material.map.dispose();
    plane?.material.dispose();
    textures.clear();
  };
  return group;
}
