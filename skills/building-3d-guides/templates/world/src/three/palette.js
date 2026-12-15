// 3D colours per theme (references/style-recipes.md). The page tokens come from core themes.js (src/theme.js);
// the accent here matches the theme accent. Parts read PALETTE when they are built: usePalette(id), then rebuild.

/** Soft toy world: today's look (light ground, royal blue, flat colours). Every theme defines every key. */
const SOFT_TOY = {
  background: 0xeef0f8,
  ground: 0xf3f4fa,
  groundVisible: true,
  slab: 0xfbfbfe,
  lane: 0xdde3fb,
  laneMark: 0xffffff,
  arrow: 0xb9c4f3,
  bay: 0xf2c230, // yellow bay outlines
  road: 0xd3daf6,
  accent: 0x2f5bea,
  accentDark: 0x2347c4,
  wall: 0xe9ecf5,
  wallTrim: 0xc9d0e6,
  steel: 0x8d96ad,
  rackUpright: 0x2f5bea,
  rackBeam: 0xf08a24,
  rackDeck: 0xb7bfd3,
  white: 0xf7f8fc,
  rubber: 0x2a2f3b,
  dark: 0x3a4152,
  metal: 0xaab2c3,
  copper: 0xd08a4a,
  yellow: 0xf5b82e,
  red: 0xe5484d,
  green: 0x2fb36d,
  amber: 0xf59e0b,
  grey: 0x9aa3b8,
  totes: [0x3d7bf0, 0x27b3a6, 0x8f9bb8, 0x5a6ee8],
  cardboard: 0xd9a86c,
  tape: 0xe8cfa4,
  trunk: 0x9b7a5c,
  leaves: [0x8fd19e, 0x7cc79a, 0xa6dca8],
  fence: 0xc4cbe0,
  glass: 0xbfd6ff,
  screen: 0x1d2433,
  signFg: '#2f5bea',
  signBg: '#ffffff',
  parkMark: '#b4a24a',
  fog: [120, 260],
  glow: false, // lane lines, arrows and bay outlines unlit (emissive look)
  halo: false, // a glowing status ring on the floor under every robot
  modeLight: {
    parked: 0x9aa3b8, toHome: 0x9aa3b8, toPick: 0x2f5bea, toDrop: 0x2f5bea,
    picking: 0x2fb36d, dropping: 0x2fb36d, toCharger: 0xf59e0b, charging: 0xf59e0b,
  },
};

/** Dark lab: near-black yard, graphite walls, cyan glow on lanes, status rings and halos. */
const DARK_LAB = {
  ...SOFT_TOY,
  background: 0x07090d,
  ground: 0x0b0e13,
  slab: 0x141a23,
  lane: 0x18212d,
  laneMark: 0x4fd8e8,
  arrow: 0x2b8794,
  bay: 0xf2c14e,
  road: 0x10161f,
  accent: 0x4fd8e8,
  accentDark: 0x2a9fb0,
  wall: 0x1a212c,
  wallTrim: 0x2a3443,
  steel: 0x3d4859,
  rackUpright: 0x2e394a,
  rackBeam: 0x4fd8e8,
  rackDeck: 0x2a3240,
  white: 0xd5dce6,
  rubber: 0x0d1015,
  dark: 0x1a1f2b,
  metal: 0x8995a8,
  yellow: 0xf2c14e,
  red: 0xff6b5e,
  green: 0x4fd18b,
  amber: 0xf2c14e,
  grey: 0x5b6678,
  totes: [0x2f4a66, 0x2b6f78, 0x3a4660, 0x35506b],
  cardboard: 0x8a6b45,
  tape: 0xa88b5c,
  trunk: 0x3a3028,
  leaves: [0x1f4a44, 0x235650, 0x1b3f3a],
  fence: 0x2a3340,
  glass: 0x1d5a66,
  screen: 0x06080b,
  signFg: '#4fd8e8',
  signBg: '#0f141b',
  parkMark: '#6f6a3a',
  fog: [90, 230],
  glow: true,
  halo: true,
  modeLight: {
    parked: 0x5b6678, toHome: 0x5b6678, toPick: 0x4fd8e8, toDrop: 0x4fd8e8,
    picking: 0x4fd18b, dropping: 0x4fd18b, toCharger: 0xf2c14e, charging: 0xf2c14e,
  },
};

/** Themed map: parchment yard on topographic contours (core topo floor), forest green and orange, toon + ink. */
const THEMED_MAP = {
  ...SOFT_TOY,
  background: 0xefe7d2,
  ground: 0xece2c8,
  groundVisible: false, // the core topo floor shows instead
  slab: 0xf6f0e0,
  lane: 0xe4d9bb,
  laneMark: 0xfffaf0,
  arrow: 0xc4b58c,
  bay: 0xe0702c,
  road: 0xdacfae,
  accent: 0x2d4a3a,
  accentDark: 0x24392d,
  wall: 0xf1eadb,
  wallTrim: 0xcdbf9c,
  steel: 0x6f6a58,
  rackUpright: 0x2d4a3a,
  rackBeam: 0xe0702c,
  rackDeck: 0xbdb291,
  white: 0xf8f3e6,
  rubber: 0x2b2a22,
  dark: 0x3c3a30,
  metal: 0xa39d8e,
  red: 0xb8382a,
  green: 0x3d7a4f,
  amber: 0xd9952a,
  grey: 0x9a9580,
  totes: [0x3b6a8c, 0x5b7a3a, 0x8a5a2b, 0x2d4a3a],
  trunk: 0x6b4a2f,
  leaves: [0x3f6b4c, 0x4f7d57, 0x5b8a5f],
  fence: 0x8a7a5a,
  glass: 0xb9cfd6,
  screen: 0x24372c,
  signFg: '#2d4a3a',
  signBg: '#f8f3e6',
  parkMark: '#a0875a',
  fog: [140, 300],
  modeLight: {
    parked: 0x9a9580, toHome: 0x9a9580, toPick: 0x3b6a8c, toDrop: 0x3b6a8c,
    picking: 0x3d7a4f, dropping: 0x3d7a4f, toCharger: 0xe0702c, charging: 0xe0702c,
  },
};

/** Palette per theme id (the ids src/theme.js offers). */
export const PALETTES = { 'soft-toy': SOFT_TOY, 'dark-lab': DARK_LAB, 'themed-map': THEMED_MAP };

/** The active palette. Parts read it at build time; usePalette() replaces its values in place. */
export const PALETTE = { ...SOFT_TOY };

/** Status light colour per robot mode (active palette). */
export const MODE_LIGHT = { ...SOFT_TOY.modeLight };

/** Make `id` the active palette (unknown ids give the soft toy palette). Returns PALETTE. */
export function usePalette(id) {
  const next = PALETTES[id] ?? SOFT_TOY;
  Object.assign(PALETTE, next);
  Object.assign(MODE_LIGHT, next.modeLight);
  return PALETTE;
}

/** '#rrggbb' of a 0xRRGGBB number (for canvas textures). */
export const cssHex = (value) => `#${value.toString(16).padStart(6, '0')}`;
