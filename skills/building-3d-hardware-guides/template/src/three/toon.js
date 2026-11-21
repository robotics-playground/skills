import * as THREE from 'three';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';

export const INK = 0x1d2433;

const gradientMap = (() => {
  const texture = new THREE.DataTexture(new Uint8Array([110, 190, 255]), 3, 1, THREE.RedFormat);
  texture.minFilter = THREE.NearestFilter;
  texture.magFilter = THREE.NearestFilter;
  texture.needsUpdate = true;
  return texture;
})();

const NO_OUTLINE = { visible: false };

export const edgeMaterial = new LineMaterial({ color: INK, linewidth: 1.2 });
edgeMaterial.userData.outlineParameters = NO_OUTLINE;

export function setEdgeResolution(width, height) {
  edgeMaterial.resolution.set(width, height);
}

export function noOutline(material) {
  material.userData.outlineParameters = NO_OUTLINE;
  return material;
}

const materialCache = new Map();

/** Cached toon material. `opacity` < 1 makes a ghost part without outline or edges. */
export function toon(color, { opacity = 1, emissive = 0x000000 } = {}) {
  const key = `${color}:${opacity}:${emissive}`;
  if (!materialCache.has(key)) {
    const material = new THREE.MeshToonMaterial({ color, gradientMap, emissive });
    if (opacity < 1) {
      material.transparent = true;
      material.opacity = opacity;
      material.depthWrite = false;
      noOutline(material);
    }
    materialCache.set(key, material);
  }
  return materialCache.get(key);
}

/** Toon material that is not shared, for a part whose colour changes at run time. */
export function uniqueToon(color) {
  return new THREE.MeshToonMaterial({ color, gradientMap });
}

/** Flat material that ignores light, for LEDs, displays and signal dots. */
export function glow(color) {
  const key = `glow:${color}`;
  if (!materialCache.has(key)) materialCache.set(key, noOutline(new THREE.MeshBasicMaterial({ color })));
  return materialCache.get(key);
}

const edgeCache = new Map();

function addEdges(target, threshold) {
  const key = `${target.geometry.uuid}:${threshold}`;
  if (!edgeCache.has(key)) {
    edgeCache.set(key, new LineSegmentsGeometry().fromEdgesGeometry(new THREE.EdgesGeometry(target.geometry, threshold)));
  }
  const lines = new LineSegments2(edgeCache.get(key), edgeMaterial);
  lines.raycast = () => {};
  target.add(lines);
}

function materialFor(color) {
  return typeof color === 'number' ? toon(color) : color;
}

/** Mesh with shadows and ink crease lines. */
export function mesh(geometry, color, { edges = true, threshold = 35 } = {}) {
  const material = materialFor(color);
  const result = new THREE.Mesh(geometry, material);
  result.castShadow = !material.transparent;
  result.receiveShadow = true;
  if (edges && !material.transparent) addEdges(result, threshold);
  return result;
}

const geometryCache = new Map();

function cached(key, create) {
  if (!geometryCache.has(key)) geometryCache.set(key, create());
  return geometryCache.get(key);
}

export function box(width, height, depth, color, options) {
  const geometry = cached(`box:${width}:${height}:${depth}`, () => new THREE.BoxGeometry(width, height, depth));
  return mesh(geometry, color, options);
}

export function cylinder(radiusTop, radiusBottom, height, color, segments = 24, options) {
  const geometry = cached(`cyl:${radiusTop}:${radiusBottom}:${height}:${segments}`,
    () => new THREE.CylinderGeometry(radiusTop, radiusBottom, height, segments));
  return mesh(geometry, color, options);
}

export function sphere(radius, color, options) {
  const geometry = cached(`sphere:${radius}`, () => new THREE.SphereGeometry(radius, 16, 12));
  return mesh(geometry, color, { edges: false, ...options });
}

/** Canvas drawing used as a texture for silkscreen, labels and displays. */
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

/** Flat textured plane laid on a surface whose normal is local +Y. */
export function decal(texture, width, depth) {
  const material = noOutline(new THREE.MeshBasicMaterial({ map: texture, transparent: true }));
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(width, depth), material);
  plane.rotation.x = -Math.PI / 2;
  plane.raycast = () => {};
  return plane;
}

/** Silkscreen text on a transparent decal, `depth` mm tall. */
export function silkLabel(text, width, depth, color = '#f4f4f4') {
  return decal(textTexture((context, pixelWidth, pixelHeight) => {
    context.fillStyle = color;
    context.font = `700 ${pixelHeight * 0.8}px "Barlow Semi Condensed", sans-serif`;
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.fillText(text, pixelWidth / 2, pixelHeight / 2 + 2);
  }, Math.round((128 * width) / depth / 2), 64), width, depth);
}

/** Group with a hover label and a pin table in local coordinates. */
export function part(label, pins = {}) {
  const group = new THREE.Group();
  group.userData.label = label;
  group.userData.pins = pins;
  return group;
}

/** World position of a named pin of a placed part. */
export function pinWorld(partGroup, name) {
  const local = partGroup.userData.pins[name];
  if (!local) throw new Error(`${partGroup.userData.label}: no pin ${name}`);
  partGroup.updateWorldMatrix(true, false);
  return partGroup.localToWorld(local.clone());
}
