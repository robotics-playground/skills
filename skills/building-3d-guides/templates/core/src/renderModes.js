import * as THREE from 'three';
import { INK, noOutline } from './materials.js';

// Render modes for a drawing-sheet product tour (style-recipes.md "Drawing sheet"):
//   shaded  the parts' own materials, optional faint ink edges
//   line    paper surfaces, ink edges and screen-space hatching in the darker areas (technical illustration)
//   xray    translucent paper shell, inner parts solid in the accent colour, ink edges
// Parts say what they are with `userData.renderRole` on the part group (inherited by its meshes):
//   'shell' (default) housing, brackets, links  · 'inner' parts inside the shell (servos, PCB, gears)
//   'prop'  context (bench, tray)                · 'keep' never changed (decals, LEDs, labels, gizmos)
// `userData.noEdges` on a group skips ink edges below it (cables, dense meshes).

export const RENDER_MODES = ['shaded', 'line', 'xray'];
export const RENDER_ROLES = ['shell', 'inner', 'prop', 'keep'];

/**
 * Role of a mesh: nearest `userData.renderRole` up the tree; unlit (MeshBasic) materials default to 'keep'.
 * Judged on the mesh's own (shaded) material, never on a mode material it wears right now. Pure.
 */
export function renderRole(object) {
  for (let current = object; current; current = current.parent) {
    const role = current.userData?.renderRole;
    if (role) return role;
  }
  const material = object.userData?.shadedMaterial ?? object.material;
  if (material && !Array.isArray(material) && material.isMeshBasicMaterial) return 'keep';
  return 'shell';
}

/** True when `userData.noEdges` is set on the object or an ancestor. Pure. */
export function edgesSkipped(object) {
  for (let current = object; current; current = current.parent) if (current.userData?.noEdges) return true;
  return false;
}

/** Next mode in RENDER_MODES order (wraps). Pure. */
export function nextMode(mode) {
  return RENDER_MODES[(RENDER_MODES.indexOf(mode) + 1) % RENDER_MODES.length];
}

/**
 * Add screen-space hatching to a Lambert or Basic material: diagonal ink lines where the lit colour is darker
 * than `levels[0]`, cross-hatching below `levels[1]`. `flat`: surface colour stays `color` (lighting only
 * shows through the hatching). Returns the material.
 */
export function addHatch(material, { ink = INK, color = 0xffffff, spacing = 6, width = 1.1, levels = [0.95, 0.62], strength = 0.85, flat = true } = {}) {
  const uniforms = {
    hatchInk: { value: new THREE.Color(ink) },
    hatchPaper: { value: new THREE.Color(color) },
    hatchSpacing: { value: spacing },
    hatchWidth: { value: width },
    hatchLevels: { value: new THREE.Vector2(...levels) },
    hatchStrength: { value: strength },
  };
  material.userData.hatch = uniforms;
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, uniforms);
    shader.fragmentShader = shader.fragmentShader
      .replace('void main() {', `uniform vec3 hatchInk; uniform vec3 hatchPaper; uniform float hatchSpacing; uniform float hatchWidth;
uniform vec2 hatchLevels; uniform float hatchStrength;
void main() {`)
      .replace('#include <opaque_fragment>', `#include <opaque_fragment>
{
  float light = dot(gl_FragColor.rgb, vec3(0.299, 0.587, 0.114));
  vec3 base = ${flat ? 'hatchPaper * (0.9 + 0.1 * clamp(light, 0.0, 1.0))' : 'gl_FragColor.rgb'};
  float a = mod(gl_FragCoord.x + gl_FragCoord.y, hatchSpacing);
  float b = mod(gl_FragCoord.x - gl_FragCoord.y, hatchSpacing);
  float lineA = step(a, hatchWidth) * step(light, hatchLevels.x);
  float lineB = step(b, hatchWidth) * step(light, hatchLevels.y);
  gl_FragColor.rgb = mix(base, hatchInk, max(lineA, lineB) * hatchStrength);
}`);
  };
  material.customProgramCacheKey = () => `hatch:${flat}`;
  return material;
}

function edgeLineMaterial(color, opacity) {
  return noOutline(new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity, depthWrite: opacity >= 1 }));
}

/**
 * Switches every mesh under `root` between the three modes. Materials are swapped, never edited, so the
 * shaded look comes back exactly. Call `refresh()` after adding meshes. Other material swappers (isolate,
 * cutaway) must be undone before `set()` and redone after.
 */
export class RenderModes {
  constructor(root, { paper = 0xf2ecdc, ink = INK, accent = 0xe2662a, edgeThreshold = 28, shadedEdges = 0.22, xrayShell = 0.07 } = {}) {
    this.root = root;
    this.mode = 'shaded';
    this.edgeThreshold = edgeThreshold;
    this.edgeCache = new Map();
    this.listeners = new Set();
    this.materials = {
      lineSurface: addHatch(new THREE.MeshLambertMaterial({ color: 0xffffff }), { ink, color: paper }),
      lineGlass: new THREE.MeshBasicMaterial({ color: paper, transparent: true, opacity: 0.35, depthWrite: false }),
      xrayShell: new THREE.MeshBasicMaterial({ color: paper, transparent: true, opacity: xrayShell, depthWrite: false }),
      xrayProp: new THREE.MeshBasicMaterial({ color: paper, transparent: true, opacity: 0.32, depthWrite: false }),
      xrayInner: new THREE.MeshLambertMaterial({ color: accent, emissive: new THREE.Color(accent).multiplyScalar(0.35) }),
    };
    for (const material of Object.values(this.materials)) {
      material.toneMapped = false;
      noOutline(material);
    }
    this.edgeMaterials = {
      shaded: edgeLineMaterial(ink, shadedEdges),
      line: edgeLineMaterial(ink, 1),
      xray: edgeLineMaterial(ink, 0.5),
      xrayInner: edgeLineMaterial(new THREE.Color(accent).multiplyScalar(0.55).getHex(), 0.9),
      xrayProp: edgeLineMaterial(ink, 0.18),
    };
    this.refresh();
  }

  /**
   * Recolour the mode materials in place (theme switch): `paper` surfaces, `ink` edges and hatching, `accent`
   * x-ray inner parts, `shadedInk` the faint edges of the shaded mode (default `ink`). Any key may be left out.
   */
  setColors({ paper, ink, accent, shadedInk = ink } = {}) {
    const m = this.materials;
    const e = this.edgeMaterials;
    if (paper !== undefined) {
      for (const material of [m.lineGlass, m.xrayShell, m.xrayProp]) material.color.set(paper);
      m.lineSurface.userData.hatch.hatchPaper.value.set(paper);
    }
    if (ink !== undefined) {
      m.lineSurface.userData.hatch.hatchInk.value.set(ink);
      for (const material of [e.line, e.xray, e.xrayProp]) material.color.set(ink);
    }
    if (shadedInk !== undefined) e.shaded.color.set(shadedInk);
    if (accent !== undefined) {
      m.xrayInner.color.set(accent);
      m.xrayInner.emissive.set(accent).multiplyScalar(0.35);
      e.xrayInner.color.set(accent).multiplyScalar(0.55);
    }
  }

  /** listener(mode) after every set(). Returns an unsubscribe function. */
  onChange(listener) {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  /** Scan the tree: remember each mesh's own material and give it ink edges (once). */
  refresh() {
    this.meshes = [];
    this.root.traverse((object) => {
      if (!object.isMesh || object.userData.edges || object.userData.cap) return;
      const role = renderRole(object);
      if (!object.userData.shadedMaterial) {
        object.userData.shadedMaterial = object.material;
        object.userData.shadedCastShadow = object.castShadow;
      }
      this.meshes.push(object);
      if (role !== 'keep' && !edgesSkipped(object) && !object.userData.modeEdges) this.addEdges(object, role);
    });
    this.apply();
  }

  addEdges(mesh, role) {
    const key = `${mesh.geometry.uuid}:${this.edgeThreshold}`;
    if (!this.edgeCache.has(key)) this.edgeCache.set(key, new THREE.EdgesGeometry(mesh.geometry, this.edgeThreshold));
    const lines = new THREE.LineSegments(this.edgeCache.get(key), this.edgeMaterials.shaded);
    lines.raycast = () => {};
    lines.userData.edges = true;
    lines.userData.role = role;
    lines.matrixAutoUpdate = false;
    mesh.add(lines);
    mesh.userData.modeEdges = lines;
  }

  /** Material a mesh gets in `mode` (its own material in shaded mode). */
  materialFor(mesh, mode = this.mode) {
    const own = mesh.userData.shadedMaterial ?? mesh.material;
    const role = renderRole(mesh);
    if (mode === 'shaded' || role === 'keep') return own;
    const glass = own.transparent;
    if (mode === 'line') return glass ? this.materials.lineGlass : this.materials.lineSurface;
    if (role === 'inner') return glass ? this.materials.xrayShell : this.materials.xrayInner;
    if (role === 'prop') return this.materials.xrayProp;
    return this.materials.xrayShell;
  }

  edgeMaterialFor(role, mode = this.mode) {
    if (mode !== 'xray') return this.edgeMaterials[mode];
    if (role === 'inner') return this.edgeMaterials.xrayInner;
    if (role === 'prop') return this.edgeMaterials.xrayProp;
    return this.edgeMaterials.xray;
  }

  /** Switch mode: 'shaded' | 'line' | 'xray'. */
  set(mode) {
    if (!RENDER_MODES.includes(mode)) throw new Error(`Unknown render mode "${mode}"`);
    this.mode = mode;
    this.apply();
    for (const listener of this.listeners) listener(mode);
  }

  apply() {
    const mode = this.mode;
    for (const mesh of this.meshes) {
      mesh.material = this.materialFor(mesh, mode);
      const role = renderRole(mesh);
      mesh.castShadow = mode === 'xray' ? role === 'inner' && mesh.userData.shadedCastShadow : mesh.userData.shadedCastShadow;
      const lines = mesh.userData.modeEdges;
      if (lines) lines.material = this.edgeMaterialFor(lines.userData.role, mode);
    }
  }
}
