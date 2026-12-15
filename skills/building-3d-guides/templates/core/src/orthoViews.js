import * as THREE from 'three';

// Live mini views (front / side / top, or any camera such as a wrist camera) drawn into small 2D canvases with
// the stage's own renderer: render into a corner of the WebGL canvas, copy that corner with drawImage before
// the main frame overwrites it. One WebGL context, the same materials, no second copy of the scene.

/** View directions: `dir` points from the target toward the camera; `up` is the screen up. */
export const ORTHO_DIRECTIONS = {
  front: { dir: [0, 0, 1], up: [0, 1, 0] },
  back: { dir: [0, 0, -1], up: [0, 1, 0] },
  side: { dir: [1, 0, 0], up: [0, 1, 0] },
  left: { dir: [-1, 0, 0], up: [0, 1, 0] },
  top: { dir: [0, 1, 0], up: [0, 0, -1] },
};

const toVector = (value) => (Array.isArray(value) ? new THREE.Vector3(...value) : value.clone());

/**
 * Frustum that fits a box ({ min, max } as [x, y, z] or Box3) seen from `direction` into a viewport of
 * width / height = aspect, with `padding` (1 = tight). Pure.
 * Returns { center: [x, y, z], left, right, top, bottom, width, height } (width, height = box extent on screen).
 */
export function orthoFrame(box, direction, aspect = 1, padding = 1.12) {
  const view = typeof direction === 'string' ? ORTHO_DIRECTIONS[direction] : direction;
  if (!view) throw new Error(`Unknown view direction "${direction}"`);
  const min = toVector(box.min);
  const max = toVector(box.max);
  const center = min.clone().add(max).multiplyScalar(0.5);
  const size = max.clone().sub(min);
  const back = toVector(view.dir).normalize();
  const up = toVector(view.up).normalize();
  const right = up.clone().cross(back).normalize();
  const extent = (axis) => Math.abs(axis.x) * size.x + Math.abs(axis.y) * size.y + Math.abs(axis.z) * size.z;
  const width = extent(right);
  const height = extent(up);
  let halfWidth = (width / 2) * padding;
  let halfHeight = (height / 2) * padding;
  if (halfWidth / halfHeight > aspect) halfHeight = halfWidth / aspect; else halfWidth = halfHeight * aspect;
  return { center: center.toArray(), left: -halfWidth, right: halfWidth, top: halfHeight, bottom: -halfHeight, width, height };
}

/** Orthographic camera looking along a named direction. Fit it with `fitOrthoCamera`. */
export function orthoCamera(direction) {
  const camera = new THREE.OrthographicCamera(-1, 1, 1, -1, -5000, 5000);
  camera.userData.direction = direction;
  return camera;
}

/** Place and size an orthographic camera so `box` fills a viewport of the given aspect. */
export function fitOrthoCamera(camera, box, aspect, padding) {
  const direction = camera.userData.direction;
  const view = ORTHO_DIRECTIONS[direction] ?? direction;
  const frame = orthoFrame(box, view, aspect, padding);
  const center = new THREE.Vector3(...frame.center);
  camera.up.copy(toVector(view.up));
  camera.position.copy(center).addScaledVector(toVector(view.dir).normalize(), 1000);
  camera.lookAt(center);
  Object.assign(camera, { left: frame.left, right: frame.right, top: frame.top, bottom: frame.bottom });
  camera.updateProjectionMatrix();
  return frame;
}

/**
 * Renders a list of cameras into their own 2D canvases, every `everyFrames` calls of `render()`.
 * Call `render()` from Stage.onFrame (it runs before the main frame, which then overwrites the corner used).
 */
export class OrthoViews {
  constructor(renderer, scene, { background = 0xf2ecdc, everyFrames = 4 } = {}) {
    this.renderer = renderer;
    this.scene = scene;
    this.background = new THREE.Color(background);
    this.everyFrames = everyFrames;
    this.views = [];
    this.count = 0;
    this.enabled = true;
  }

  /** Add a view: a canvas element and any camera. `fit(box)` refits orthographic cameras made by `addOrtho`. */
  add(name, canvas, camera, { onRender } = {}) {
    const view = { name, canvas, camera, context: canvas.getContext('2d'), onRender };
    this.views.push(view);
    return view;
  }

  addOrtho(name, canvas, direction = name) {
    return this.add(name, canvas, orthoCamera(direction)).camera;
  }

  /** Refit every orthographic view to a box (Box3 or { min, max }). Returns { name: frame }. */
  fit(box) {
    const frames = {};
    for (const view of this.views) {
      if (!view.camera.isOrthographicCamera || !view.camera.userData.direction) continue;
      const aspect = (view.canvas.clientWidth || view.canvas.width) / (view.canvas.clientHeight || view.canvas.height || 1);
      frames[view.name] = fitOrthoCamera(view.camera, box, aspect);
    }
    return frames;
  }

  render(force = false) {
    this.count += 1;
    if (!this.enabled || (!force && this.count % this.everyFrames !== 0)) return;
    const { renderer } = this;
    const ratio = renderer.getPixelRatio();
    const source = renderer.domElement;
    const size = renderer.getSize(new THREE.Vector2());
    const clearColor = renderer.getClearColor(new THREE.Color());
    const clearAlpha = renderer.getClearAlpha();
    const autoShadow = renderer.shadowMap.autoUpdate;
    renderer.shadowMap.autoUpdate = false; // the main frame keeps the shadow map fresh
    renderer.setScissorTest(true);
    renderer.setClearColor(this.background, 1);
    for (const view of this.views) {
      const width = Math.max(1, Math.min(view.canvas.clientWidth, size.x));
      const height = Math.max(1, Math.min(view.canvas.clientHeight, size.y));
      if (!view.canvas.offsetParent && view.canvas.clientWidth === 0) continue; // hidden (collapsed drawer)
      const pixelWidth = Math.round(width * ratio);
      const pixelHeight = Math.round(height * ratio);
      if (view.canvas.width !== pixelWidth || view.canvas.height !== pixelHeight) {
        view.canvas.width = pixelWidth;
        view.canvas.height = pixelHeight;
      }
      if (view.camera.isPerspectiveCamera && view.camera.aspect !== width / height) {
        view.camera.aspect = width / height;
        view.camera.updateProjectionMatrix();
      }
      renderer.setViewport(0, 0, width, height);
      renderer.setScissor(0, 0, width, height);
      renderer.clear();
      view.onRender?.(true);
      renderer.render(this.scene, view.camera);
      view.onRender?.(false);
      view.context.drawImage(source, 0, source.height - pixelHeight, pixelWidth, pixelHeight, 0, 0, pixelWidth, pixelHeight);
    }
    renderer.setScissorTest(false);
    renderer.setViewport(0, 0, size.x, size.y);
    renderer.setClearColor(clearColor, clearAlpha);
    renderer.shadowMap.autoUpdate = autoShadow;
  }
}
