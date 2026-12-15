import * as THREE from 'three';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';

// Two looks share one part code base:
//   'toon'     MeshToonMaterial with a 3-step gradient map, ink outlines and crease edges (drawn look).
//   'physical' MeshPhysicalMaterial presets lit by a RoomEnvironment (studio look, see environment.js).
// Call setLook() once, before any part is built. Parts ask for `material(color, { kind })` and get the right one.

/** Ink colour for outlines, crease edges and leader lines. */
export const INK = 0x1d2433;

let look = 'toon';
let physicalKinds = new Set();

/**
 * Choose the material look for every part built after this call: 'toon' (default) or 'physical'.
 * `physicalKinds` (themes): material kinds that stay physical in the toon look, e.g. ['metal'] for toon + metal.
 */
export function setLook(name, { physicalKinds: kinds = [] } = {}) {
  if (name !== 'toon' && name !== 'physical') throw new Error(`Unknown look "${name}" (toon | physical)`);
  look = name;
  physicalKinds = new Set(kinds);
}

/** Current look: 'toon' or 'physical'. */
export function getLook() {
  return look;
}

const NO_OUTLINE = { visible: false };

/** Mark a material so OutlineEffect draws no ink outline around it. Returns the material. */
export function noOutline(material) {
  material.userData.outlineParameters = NO_OUTLINE;
  return material;
}

/** Shared material of the crease edges (LineSegments2). Stage keeps its resolution in step with the canvas. */
export const edgeMaterial = noOutline(new LineMaterial({ color: INK, linewidth: 1.2 }));

/** Set the pixel size the edge lines are drawn for. Stage calls this on resize. */
export function setEdgeResolution(width, height) {
  edgeMaterial.resolution.set(width, height);
}

const gradientMap = (() => {
  const texture = new THREE.DataTexture(new Uint8Array([110, 190, 255]), 3, 1, THREE.RedFormat);
  texture.minFilter = THREE.NearestFilter;
  texture.magFilter = THREE.NearestFilter;
  texture.needsUpdate = true;
  return texture;
})();

/**
 * Physical material presets by what the part is made of. Values from detail-standard.md.
 * `material(color, { kind })` merges the preset with the colour.
 */
export const PHYSICAL_PRESETS = {
  plastic: { roughness: 0.5, clearcoat: 0.25, clearcoatRoughness: 0.4 },
  matte: { roughness: 0.85 },
  rubber: { roughness: 0.7, sheen: 0.45, sheenRoughness: 0.6 },
  metal: { metalness: 0.9, roughness: 0.32 },
  gold: { metalness: 1, roughness: 0.28 },
  pcb: { roughness: 0.42, clearcoat: 0.6, clearcoatRoughness: 0.25 },
  paint: { roughness: 0.38, clearcoat: 0.5, clearcoatRoughness: 0.3 },
  ceramic: { roughness: 0.3, clearcoat: 0.35 },
  wood: { roughness: 0.78 },
  acrylic: { roughness: 0.05, clearcoat: 1, opacity: 0.2, envMapIntensity: 1.8 },
  glass: { roughness: 0.02, metalness: 0, opacity: 0.18, envMapIntensity: 2 },
};

const cache = new Map();

function cached(key, create) {
  if (!cache.has(key)) cache.set(key, create());
  return cache.get(key);
}

function makeTransparent(material, opacity) {
  material.transparent = true;
  material.opacity = opacity;
  material.depthWrite = false;
  return noOutline(material);
}

/** Cached toon material, whatever the look. `opacity` < 1 gives a ghost without outline or edges. */
export function toon(color, { opacity = 1, emissive = 0x000000 } = {}) {
  return cached(`toon:${color}:${opacity}:${emissive}`, () => {
    const material = new THREE.MeshToonMaterial({ color, gradientMap, emissive });
    return opacity < 1 ? makeTransparent(material, opacity) : material;
  });
}

/** Cached physical material from a preset, whatever the look. `overrides` are MeshPhysicalMaterial options. */
export function physical(kind, color, overrides = {}) {
  const preset = PHYSICAL_PRESETS[kind];
  if (!preset) throw new Error(`Unknown material kind "${kind}"`);
  return cached(`physical:${kind}:${color}:${JSON.stringify(overrides)}`, () => {
    const { opacity, ...rest } = { ...preset, ...overrides };
    const material = new THREE.MeshPhysicalMaterial({ color, ...rest });
    if (rest.sheen) material.sheenColor = new THREE.Color(color);
    return opacity !== undefined && opacity < 1 ? makeTransparent(material, opacity) : material;
  });
}

/**
 * Look-aware cached material: toon in the toon look, the `kind` preset in the physical look.
 * kind: a key of PHYSICAL_PRESETS (default 'plastic'). `opacity` < 1 makes a ghost in both looks.
 */
export function material(color, { kind = 'plastic', opacity = 1, emissive = 0x000000 } = {}) {
  if (look === 'toon' && !physicalKinds.has(kind)) {
    const toonOpacity = opacity < 1 ? opacity : (PHYSICAL_PRESETS[kind]?.opacity !== undefined ? 0.3 : 1);
    return toon(color, { opacity: toonOpacity, emissive });
  }
  return physical(kind, color, opacity < 1 ? { opacity } : {});
}

/** Material that is not shared, for a part whose colour or opacity changes at run time. */
export function uniqueMaterial(color, { kind = 'plastic' } = {}) {
  if (look === 'toon') return new THREE.MeshToonMaterial({ color, gradientMap });
  const { opacity, ...rest } = PHYSICAL_PRESETS[kind] ?? {};
  const result = new THREE.MeshPhysicalMaterial({ color, ...rest });
  return opacity !== undefined ? makeTransparent(result, opacity) : result;
}

/** Flat material that ignores light, for LEDs, displays and signal dots. */
export function glow(color) {
  return cached(`glow:${color}`, () => noOutline(new THREE.MeshBasicMaterial({ color })));
}

/** Colour mixed toward grey and paper white: the tint of a ghosted part. Pure; `color` is a 0xRRGGBB number. */
export function ghostColor(color, { desaturate = 0.8, lighten = 0.45 } = {}) {
  const r = (color >> 16) & 255;
  const g = (color >> 8) & 255;
  const b = color & 255;
  const grey = 0.299 * r + 0.587 * g + 0.114 * b;
  const mix = (channel) => {
    const flat = channel + (grey - channel) * desaturate;
    return Math.round(flat + (255 - flat) * lighten);
  };
  return (mix(r) << 16) | (mix(g) << 8) | mix(b);
}

const ghostCache = new WeakMap();

/** Translucent, desaturated stand-in for `source` (used by isolate). Cached per source material. */
export function ghostMaterial(source, opacity = 0.14) {
  if (!ghostCache.has(source)) {
    const color = source.color ? source.color.getHex() : 0x999999;
    ghostCache.set(source, makeTransparent(new THREE.MeshBasicMaterial({ color: ghostColor(color) }), opacity));
  }
  return ghostCache.get(source);
}
