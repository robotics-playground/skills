import * as THREE from 'three';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { edgeMaterial, getLook, material, noOutline } from './materials.js';

// Mesh helpers. Sizes in scene units (the lesson shell uses mm). Geometry is cached by its parameters.

const geometryCache = new Map();
const edgeCache = new Map();

/** Cached geometry: `create()` runs once per key. */
export function cachedGeometry(key, create) {
  if (!geometryCache.has(key)) geometryCache.set(key, create());
  return geometryCache.get(key);
}

function addEdges(target, threshold) {
  const key = `${target.geometry.uuid}:${threshold}`;
  if (!edgeCache.has(key)) {
    edgeCache.set(key, new LineSegmentsGeometry().fromEdgesGeometry(new THREE.EdgesGeometry(target.geometry, threshold)));
  }
  const lines = new LineSegments2(edgeCache.get(key), edgeMaterial);
  lines.raycast = () => {};
  lines.userData.edges = true;
  target.add(lines);
}

/**
 * Mesh with shadows and (in the toon look) ink crease lines.
 * `color` is a 0xRRGGBB number (look-aware material of `kind`) or a ready material.
 * options: { edges (default: toon look only), threshold (crease angle, degrees), kind (material preset) }.
 */
export function mesh(geometry, color, { edges, threshold = 35, kind } = {}) {
  const surface = typeof color === 'number' ? material(color, { kind }) : color;
  const result = new THREE.Mesh(geometry, surface);
  result.castShadow = !surface.transparent;
  result.receiveShadow = true;
  const drawEdges = edges ?? getLook() === 'toon';
  if (drawEdges && !surface.transparent) addEdges(result, threshold);
  return result;
}

/** Box centred on the origin. */
export function box(width, height, depth, color, options) {
  return mesh(cachedGeometry(`box:${width}:${height}:${depth}`, () => new THREE.BoxGeometry(width, height, depth)), color, options);
}

/** Box with rounded (bevelled) edges, `radius` in scene units, centred on the origin. */
export function roundedBox(width, height, depth, color, { radius = Math.min(width, height, depth) * 0.08, segments = 2, ...options } = {}) {
  const geometry = cachedGeometry(`rbox:${width}:${height}:${depth}:${radius}:${segments}`,
    () => new RoundedBoxGeometry(width, height, depth, segments, radius));
  return mesh(geometry, color, { threshold: 50, ...options });
}

/** Cylinder along local Y, centred on the origin. */
export function cylinder(radiusTop, radiusBottom, height, color, segments = 24, options) {
  const geometry = cachedGeometry(`cyl:${radiusTop}:${radiusBottom}:${height}:${segments}`,
    () => new THREE.CylinderGeometry(radiusTop, radiusBottom, height, segments));
  return mesh(geometry, color, options);
}

/** Sphere; no crease edges. */
export function sphere(radius, color, options) {
  const geometry = cachedGeometry(`sphere:${radius}`, () => new THREE.SphereGeometry(radius, 16, 12));
  return mesh(geometry, color, { edges: false, ...options });
}

/** Lathe (turned) solid from [radius, y] profile points, around local Y. */
export function lathe(key, profile, color, { segments = 24, ...options } = {}) {
  const geometry = cachedGeometry(`lathe:${key}`, () => new THREE.LatheGeometry(profile.map(([r, y]) => new THREE.Vector2(r, y)), segments));
  return mesh(geometry, color, { threshold: 40, ...options });
}

/** Extruded THREE.Shape with a small bevel, extruded along local +Z by `depth`. */
export function extrude(key, shape, depth, color, { bevel = 0, curveSegments = 24, ...options } = {}) {
  const geometry = cachedGeometry(`extrude:${key}`, () => new THREE.ExtrudeGeometry(shape, {
    depth, curveSegments, bevelEnabled: bevel > 0, bevelSize: bevel, bevelThickness: bevel, bevelSegments: 2,
  }));
  return mesh(geometry, color, options);
}

/** Canvas drawing used as a texture for silkscreen, labels and displays. `draw(context, width, height)`. */
export function textTexture(draw, width, height) {
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  draw(canvas.getContext('2d'), width, height);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 4;
  return texture;
}

/** Flat textured plane laid on a surface whose normal is local +Y. Not pickable. */
export function decal(texture, width, depth) {
  const surface = noOutline(new THREE.MeshBasicMaterial({ map: texture, transparent: true }));
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(width, depth), surface);
  plane.rotation.x = -Math.PI / 2;
  plane.raycast = () => {};
  return plane;
}

/** Silkscreen text on a transparent decal, `depth` tall. `font` is a CSS font family list. */
export function silkLabel(text, width, depth, color = '#f4f4f4', font = '"Barlow Semi Condensed", sans-serif') {
  return decal(textTexture((context, pixelWidth, pixelHeight) => {
    context.fillStyle = color;
    context.font = `700 ${pixelHeight * 0.8}px ${font}`;
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.fillText(text, pixelWidth / 2, pixelHeight / 2 + 2);
  }, Math.max(16, Math.round((128 * width) / depth / 2)), 64), width, depth);
}
