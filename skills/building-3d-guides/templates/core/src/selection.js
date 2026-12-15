import * as THREE from 'three';
import { ghostMaterial } from './materials.js';

/** Screen rectangle around projected points [{ x, y }]. Pure. Returns { left, top, right, bottom, width, height }. */
export function screenRect(points) {
  const xs = points.map((point) => point.x);
  const ys = points.map((point) => point.y);
  const left = Math.min(...xs);
  const top = Math.min(...ys);
  const right = Math.max(...xs);
  const bottom = Math.max(...ys);
  return { left, top, right, bottom, width: right - left, height: bottom - top };
}

function corners(box) {
  const { min, max } = box;
  const result = [];
  for (const x of [min.x, max.x]) for (const y of [min.y, max.y]) for (const z of [min.z, max.z]) result.push(new THREE.Vector3(x, y, z));
  return result;
}

const asList = (value) => (value ? (Array.isArray(value) ? value : [value]) : []);

/**
 * Hover and click picking on a Stage, plus:
 *  - isolate(objects): every other mesh becomes a translucent, desaturated ghost; ink edges hide;
 *  - corner-bracket box and floating name tag around the selected object (needs `overlay`);
 *  - a hover tooltip with the part label (needs `tooltip`).
 * options: { overlay: HTMLElement over the canvas, tooltip: HTMLElement, brackets: true,
 *            test(object): which ancestor counts as a part (default: has userData.label),
 *            isolateOnSelect: false, label(object): name tag text }.
 */
export class Selection {
  constructor(stage, options = {}) {
    this.stage = stage;
    this.options = { brackets: true, isolateOnSelect: false, label: (object) => object.userData.label ?? object.name, ...options };
    this.hovered = null;
    this.selected = null;
    this.ghosted = new Map(); // object -> { material, visible }
    this.listeners = { hover: new Set(), select: new Set() };
    this.enabled = true;

    if (this.options.overlay && this.options.brackets) {
      this.box = document.createElement('div');
      this.box.className = 'sel-box';
      this.box.hidden = true;
      this.box.innerHTML = '<i class="tl"></i><i class="tr"></i><i class="bl"></i><i class="br"></i><span class="sel-tag"></span>';
      this.options.overlay.append(this.box);
    }

    const canvas = stage.renderer.domElement;
    let down = null;
    canvas.addEventListener('pointermove', (event) => this.onPointerMove(event));
    canvas.addEventListener('pointerleave', () => this.setHover(null));
    canvas.addEventListener('pointerdown', (event) => { down = { x: event.clientX, y: event.clientY, button: event.button }; });
    canvas.addEventListener('pointerup', (event) => {
      if (!down || down.button !== 0 || !this.enabled) return;
      const moved = Math.hypot(event.clientX - down.x, event.clientY - down.y);
      down = null;
      if (moved > 5) return; // a drag, not a click
      this.select(this.stage.pick(event, this.options.test));
    });
    stage.onFrame(() => this.update());
  }

  /** listener(object | null, event) when the hovered part changes. Returns an unsubscribe function. */
  onHover(listener) {
    this.listeners.hover.add(listener);
    return () => this.listeners.hover.delete(listener);
  }

  /** listener(object | null) when the selection changes (click in 3D or select()). Returns an unsubscribe function. */
  onSelect(listener) {
    this.listeners.select.add(listener);
    return () => this.listeners.select.delete(listener);
  }

  onPointerMove(event) {
    if (!this.enabled) return;
    const object = this.stage.pick(event, this.options.test);
    this.setHover(object, event);
    const { tooltip } = this.options;
    if (!tooltip) return;
    tooltip.hidden = !object;
    if (!object) return;
    const bounds = this.stage.container.getBoundingClientRect();
    tooltip.textContent = object.userData.label ?? object.name;
    tooltip.style.left = `${event.clientX - bounds.left}px`;
    tooltip.style.top = `${event.clientY - bounds.top}px`;
  }

  setHover(object, event) {
    if (object === this.hovered) return;
    this.hovered = object;
    if (!object && this.options.tooltip) this.options.tooltip.hidden = true;
    this.stage.renderer.domElement.style.cursor = object ? 'pointer' : '';
    for (const listener of this.listeners.hover) listener(object, event);
  }

  /** Select an object (or null). `silent` skips the onSelect listeners. */
  select(object, { silent = false } = {}) {
    this.selected = object ?? null;
    if (this.options.isolateOnSelect) this.isolate(this.selected);
    if (this.box) {
      this.box.hidden = !this.selected;
      this.box.querySelector('.sel-tag').textContent = this.selected ? this.options.label(this.selected) : '';
    }
    if (!silent) for (const listener of this.listeners.select) listener(this.selected);
  }

  /**
   * Keep `objects` (one or a list) solid and ghost every other mesh of the current content.
   * null or an empty list restores everything.
   */
  isolate(objects) {
    this.restore();
    const keep = asList(objects).filter(Boolean);
    const root = this.stage.content?.root;
    if (!keep.length || !root) return;
    const kept = new Set();
    for (const object of keep) object.traverse((child) => kept.add(child));
    root.traverse((object) => {
      if (kept.has(object)) return;
      if (object.userData.edges || object.isLine || object.isLineSegments || object.isPoints) {
        this.ghosted.set(object, { visible: object.visible });
        object.visible = false;
      } else if (object.isMesh && object.material && !Array.isArray(object.material)) {
        this.ghosted.set(object, { material: object.material, visible: object.visible });
        object.material = ghostMaterial(object.material);
        object.userData.ghosted = true;
        object.castShadow = false;
      }
    });
    this.isolated = keep;
  }

  /** Undo isolate. */
  restore() {
    for (const [object, saved] of this.ghosted) {
      if (saved.material) {
        object.material = saved.material;
        object.userData.ghosted = false;
        object.castShadow = !saved.material.transparent;
      } else {
        object.visible = saved.visible;
      }
    }
    this.ghosted.clear();
    this.isolated = null;
  }

  /** Clear selection, hover and isolate (call when the content changes). */
  reset() {
    this.restore();
    this.hovered = null;
    this.select(null, { silent: true });
  }

  /** Place the bracket box over the selected object. Runs every frame. */
  update() {
    if (!this.box || !this.selected) return;
    const box = new THREE.Box3().setFromObject(this.selected);
    if (box.isEmpty() || !this.selected.visible) {
      this.box.hidden = true;
      return;
    }
    const rect = screenRect(corners(box).map((corner) => this.stage.project(corner)));
    const pad = 6;
    this.box.hidden = false;
    Object.assign(this.box.style, {
      left: `${rect.left - pad}px`, top: `${rect.top - pad}px`,
      width: `${rect.width + pad * 2}px`, height: `${rect.height + pad * 2}px`,
    });
  }
}
