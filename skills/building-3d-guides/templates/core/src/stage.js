import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { OutlineEffect } from 'three/addons/effects/OutlineEffect.js';
import { applyRoomEnvironment, applyToneMapping } from './environment.js';
import { isTyping } from './keys.js';
import { getLook, noOutline, setEdgeResolution } from './materials.js';
import { findAncestor } from './part.js';

const ROTATE_STEP = THREE.MathUtils.degToRad(15);
const PAN_SPEED = 0.6;
const ORTHO_DISTANCE = 1000;

/** Orthographic zoom that fits a sphere of `radius` into a width x height viewport (CSS px). Pure. */
export function fitZoom(radius, width, height) {
  return Math.min(width, height) / (2 * radius);
}

/** Perspective camera distance that fits a sphere of `radius` for a vertical fov (degrees) and aspect. Pure. */
export function fitDistance(radius, fovDegrees, aspect) {
  const vertical = THREE.MathUtils.degToRad(fovDegrees) / 2;
  const horizontal = Math.atan(Math.tan(vertical) * aspect);
  return radius / Math.sin(Math.min(vertical, horizontal));
}

const DEFAULTS = {
  camera: 'orthographic', // or 'perspective'
  fov: 35, // perspective only, degrees
  look: undefined, // 'toon' | 'physical'; default: materials.getLook()
  outline: undefined, // ink outline pass; default: toon look
  toneMapping: undefined, // 'none' | 'neutral' | 'aces' | 'agx'; default: neutral for physical, none for toon
  exposure: 1,
  environment: undefined, // RoomEnvironment intensity; default 0.75 for physical, 0 (off) for toon
  shadows: true,
  ground: true, // shadow-catcher plane under the content
  mouse: 'pan', // 'pan': left drag pans, right orbits (board guides); 'orbit': left orbits, right pans
  polar: [0.25, Math.PI - 0.25], // orbit limits in radians; the default allows views from below
  view: { polar: 56, azimuth: -32 }, // default camera angles in degrees
  keys: { rotateLeft: 'q', rotateRight: 'r', pan: true }, // false: no keyboard camera control
  maxPixelRatio: 2,
  lights: { hemisphere: undefined, sun: undefined }, // intensities; defaults per look
};

/**
 * Renderer, camera (orthographic or perspective), OrbitControls, lights, picking, resize, thumbnails.
 * Content shown is `{ root, view?: { target?, radius?, polar?, azimuth? }, animate?(seconds) }`.
 */
export class Stage {
  constructor(container, options = {}) {
    this.options = { ...DEFAULTS, ...options, view: { ...DEFAULTS.view, ...options.view }, lights: { ...DEFAULTS.lights, ...options.lights } };
    const o = this.options;
    this.look = o.look ?? getLook();
    const physical = this.look === 'physical';

    this.container = container;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: false });
    this.pixelRatio = Math.min(window.devicePixelRatio || 1, o.maxPixelRatio);
    this.renderer.setPixelRatio(this.pixelRatio);
    this.renderer.shadowMap.enabled = o.shadows;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    applyToneMapping(this.renderer, o.toneMapping ?? (physical ? 'neutral' : 'none'), o.exposure);
    container.appendChild(this.renderer.domElement);
    this.outline = (o.outline ?? !physical) ? new OutlineEffect(this.renderer, { defaultThickness: 0.0032, defaultColor: [0.11, 0.14, 0.2] }) : null;

    this.scene = new THREE.Scene();
    const environment = o.environment ?? (physical ? 0.75 : 0);
    if (environment > 0) this.environmentTexture = applyRoomEnvironment(this.renderer, this.scene, { intensity: environment });
    this.hemisphere = new THREE.HemisphereLight(0xffffff, 0xeadfcd, o.lights.hemisphere ?? (physical ? 0.55 : 1.4));
    this.sun = new THREE.DirectionalLight(0xffffff, o.lights.sun ?? (physical ? 1.6 : 2.0));
    this.sun.castShadow = o.shadows;
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.radius = 6;
    this.sun.shadow.bias = -0.0005;
    this.scene.add(this.hemisphere, this.sun, this.sun.target);

    if (o.ground) {
      this.ground = new THREE.Mesh(new THREE.PlaneGeometry(4000, 4000), noOutline(new THREE.ShadowMaterial({ opacity: 0.13 })));
      this.ground.rotation.x = -Math.PI / 2;
      this.ground.receiveShadow = true;
      this.ground.raycast = () => {};
      this.scene.add(this.ground);
    }

    this.perspective = o.camera === 'perspective';
    this.camera = this.perspective
      ? new THREE.PerspectiveCamera(o.fov, 1, 0.5, 20000)
      : new THREE.OrthographicCamera(-1, 1, 1, -1, -5000, 5000);
    this.distance = ORTHO_DISTANCE;
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    const [primary, secondary] = o.mouse === 'orbit' ? [THREE.MOUSE.ROTATE, THREE.MOUSE.PAN] : [THREE.MOUSE.PAN, THREE.MOUSE.ROTATE];
    this.controls.mouseButtons = { LEFT: primary, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: secondary };
    this.controls.touches = o.mouse === 'orbit'
      ? { ONE: THREE.TOUCH.ROTATE, TWO: THREE.TOUCH.DOLLY_PAN }
      : { ONE: THREE.TOUCH.PAN, TWO: THREE.TOUCH.DOLLY_ROTATE };
    this.controls.screenSpacePanning = true;
    this.controls.enableDamping = true;
    [this.controls.minPolarAngle, this.controls.maxPolarAngle] = o.polar;

    this.content = null;
    this.frameCallbacks = [];
    this.timer = new THREE.Timer();
    this.raycaster = new THREE.Raycaster();
    this.keys = new Set();
    this.flight = null;

    this.resize();
    new ResizeObserver(() => this.resize()).observe(container);
    if (o.keys) {
      window.addEventListener('keydown', (event) => this.onKey(event, true));
      window.addEventListener('keyup', (event) => this.onKey(event, false));
      window.addEventListener('blur', () => this.keys.clear());
    }
    this.renderer.setAnimationLoop(() => this.tick());
  }

  get width() { return this.container.clientWidth || 1; }
  get height() { return this.container.clientHeight || 1; }

  /** Render one frame of `scene` with `camera` (ink outline pass in the toon look). */
  render(scene = this.scene, camera = this.camera) {
    if (this.outline) this.outline.render(scene, camera); else this.renderer.render(scene, camera);
  }

  resize() {
    const { width, height } = this;
    this.renderer.setSize(width, height, false);
    this.renderer.domElement.style.width = `${width}px`;
    this.renderer.domElement.style.height = `${height}px`;
    this.fitCamera(this.camera, width, height);
    setEdgeResolution(width, height);
  }

  fitCamera(camera, width, height) {
    if (camera.isPerspectiveCamera) camera.aspect = width / height;
    else Object.assign(camera, { left: -width / 2, right: width / 2, top: height / 2, bottom: -height / 2 });
    camera.updateProjectionMatrix();
  }

  /** Pixel ratio (clamped to options.maxPixelRatio). Used by quality.js. */
  setPixelRatio(ratio) {
    this.pixelRatio = Math.min(ratio, this.options.maxPixelRatio);
    this.renderer.setPixelRatio(this.pixelRatio);
    this.resize();
  }

  /** Low quality: no shadows. */
  setLowQuality(on) {
    this.renderer.shadowMap.enabled = this.options.shadows && !on;
    this.sun.castShadow = this.options.shadows && !on;
    this.scene.traverse((object) => { if (object.material) object.material.needsUpdate = true; });
  }

  /** Show content: { root, view: { target, radius, polar, azimuth }, animate(seconds) }. */
  setContent(content) {
    if (this.content) this.scene.remove(this.content.root);
    this.content = content;
    this.scene.add(content.root);
    content.root.updateWorldMatrix(true, true);
    this.home = this.viewFor(content);
    this.resetView();
  }

  viewFor(content) {
    const sphere = new THREE.Box3().setFromObject(content.root).getBoundingSphere(new THREE.Sphere());
    const view = content.view ?? {};
    const target = view.target ? new THREE.Vector3(...view.target) : sphere.center.clone();
    const radius = view.radius ?? sphere.radius;
    const polar = THREE.MathUtils.degToRad(view.polar ?? this.options.view.polar);
    const azimuth = THREE.MathUtils.degToRad(view.azimuth ?? this.options.view.azimuth);
    return { target, radius, sphere, polar, azimuth };
  }

  /** Put the camera at the home view of the current content. */
  resetView() {
    const { target, radius, polar, azimuth } = this.home;
    this.flight = null;
    if (this.perspective) {
      this.distance = fitDistance(radius, this.camera.fov, this.width / this.height);
      this.controls.minDistance = this.distance * 0.15;
      this.controls.maxDistance = this.distance * 3;
    } else {
      this.camera.zoom = fitZoom(radius, this.width, this.height);
      this.controls.minZoom = this.camera.zoom * 0.4;
      this.controls.maxZoom = this.camera.zoom * 8;
      this.camera.updateProjectionMatrix();
    }
    this.placeCamera(target, azimuth, polar);
    this.fitShadow();
  }

  placeCamera(target, azimuth, polar, distance = this.perspective ? this.distance : ORTHO_DISTANCE) {
    const offset = new THREE.Vector3().setFromSphericalCoords(distance, polar, azimuth);
    this.controls.target.copy(target);
    this.camera.position.copy(target).add(offset);
    this.camera.lookAt(target);
    this.controls.update();
  }

  currentSpherical() {
    return new THREE.Spherical().setFromVector3(this.camera.position.clone().sub(this.controls.target));
  }

  fitShadow() {
    const { sphere } = this.home;
    const reach = sphere.radius * 1.4;
    const shadowCamera = this.sun.shadow.camera;
    Object.assign(shadowCamera, { left: -reach, right: reach, top: reach, bottom: -reach, near: 1, far: reach * 8 });
    shadowCamera.updateProjectionMatrix();
    this.sun.position.copy(sphere.center).add(new THREE.Vector3(-0.5, 1.6, 0.9).normalize().multiplyScalar(reach * 3));
    this.sun.target.position.copy(sphere.center);
    const groundY = this.content ? new THREE.Box3().setFromObject(this.content.root).min.y - 0.01 : 0;
    if (this.ground && this.content) this.ground.position.y = groundY;
    this.floor?.userData.fit?.(sphere, groundY, this.home.azimuth);
  }

  /**
   * Change the look at run time (themes.js applyTheme): outline pass and its colour, tone mapping, environment,
   * light colours and intensities, shadow softness and darkness. Same defaults per look as the constructor.
   * Materials are chosen when parts are built: rebuild the content after a toon <-> physical change.
   * options: { look, outline, outlineColor: 0xRRGGBB, toneMapping, exposure, environment,
   *            lights: { hemisphere, sun, sky, ground, sunColor }, shadow: { radius, opacity } }
   */
  configureLook({ look = this.look, outline, outlineColor, toneMapping, exposure = 1, environment, lights = {}, shadow = {} } = {}) {
    this.look = look;
    const physical = look === 'physical';
    applyToneMapping(this.renderer, toneMapping ?? (physical ? 'neutral' : 'none'), exposure);
    const ink = outlineColor ?? 0x1d2433; // OutlineEffect takes the colour as sRGB 0..1 numbers
    this.outline = (outline ?? !physical)
      ? new OutlineEffect(this.renderer, { defaultThickness: 0.0032, defaultColor: [(ink >> 16) & 255, (ink >> 8) & 255, ink & 255].map((c) => c / 255) })
      : null;
    this.environmentTexture?.dispose();
    this.environmentTexture = null;
    this.scene.environment = null;
    const intensity = environment ?? (physical ? 0.75 : 0);
    if (intensity > 0) this.environmentTexture = applyRoomEnvironment(this.renderer, this.scene, { intensity });
    this.hemisphere.intensity = lights.hemisphere ?? (physical ? 0.55 : 1.4);
    this.hemisphere.color.set(lights.sky ?? 0xffffff);
    this.hemisphere.groundColor.set(lights.ground ?? 0xeadfcd);
    this.sun.intensity = lights.sun ?? (physical ? 1.6 : 2.0);
    this.sun.color.set(lights.sunColor ?? 0xffffff);
    this.sun.shadow.radius = shadow.radius ?? 6;
    if (this.ground) this.ground.material.opacity = shadow.opacity ?? 0.13;
    this.scene.traverse((object) => { if (object.material) object.material.needsUpdate = true; });
  }

  /**
   * Floor under every content (themes.js createFloor), or null for none. A floor with `userData.fit(sphere, groundY, azimuth)`
   * is sized and placed for each content; the previous floor is removed and its `userData.dispose()` called.
   */
  setFloor(floor) {
    if (this.floor) {
      this.scene.remove(this.floor);
      this.floor.userData.dispose?.();
    }
    this.floor = floor ?? null;
    if (!this.floor) return;
    this.scene.add(this.floor);
    if (this.home) this.fitShadow();
  }

  /** Turn the view by one step (15°) around the vertical axis; direction -1 or 1. */
  rotate(direction) {
    const spherical = this.currentSpherical();
    this.placeCamera(this.controls.target.clone(), spherical.theta + direction * ROTATE_STEP, spherical.phi, spherical.radius);
  }

  /** Mirror the camera to the other side of the horizontal plane: top view to bottom view and back. Returns true when now below. */
  flip() {
    const spherical = this.currentSpherical();
    this.placeCamera(this.controls.target.clone(), spherical.theta, Math.PI - spherical.phi, spherical.radius);
    return spherical.phi < Math.PI / 2;
  }

  /** Zoom in (factor > 1) or out (factor < 1). */
  zoomBy(factor) {
    if (this.perspective) {
      const spherical = this.currentSpherical();
      const radius = THREE.MathUtils.clamp(spherical.radius / factor, this.controls.minDistance, this.controls.maxDistance);
      this.placeCamera(this.controls.target.clone(), spherical.theta, spherical.phi, radius);
      return;
    }
    this.camera.zoom = THREE.MathUtils.clamp(this.camera.zoom * factor, this.controls.minZoom, this.controls.maxZoom);
    this.camera.updateProjectionMatrix();
  }

  /**
   * Fly the camera to look at `target` ([x, y, z] or Vector3), keeping the angle. `radius` (optional) frames a
   * sphere of that size. Animated over `seconds`.
   */
  flyTo(target, { radius, seconds = 0.7 } = {}) {
    const to = Array.isArray(target) ? new THREE.Vector3(...target) : target.clone();
    const spherical = this.currentSpherical();
    const endDistance = this.perspective && radius ? fitDistance(radius, this.camera.fov, this.width / this.height) : spherical.radius;
    const endZoom = !this.perspective && radius ? fitZoom(radius, this.width, this.height) : this.camera.zoom;
    this.flight = {
      time: 0, seconds,
      fromTarget: this.controls.target.clone(), toTarget: to,
      fromDistance: spherical.radius, toDistance: endDistance,
      fromZoom: this.camera.zoom, toZoom: endZoom,
      theta: spherical.theta, phi: spherical.phi,
    };
  }

  /** Fly to frame an object (its bounding sphere). */
  flyToObject(object, { padding = 1.3, seconds } = {}) {
    const sphere = new THREE.Box3().setFromObject(object).getBoundingSphere(new THREE.Sphere());
    this.flyTo(sphere.center, { radius: Math.max(sphere.radius * padding, 1e-3), seconds });
  }

  updateFlight(seconds) {
    const flight = this.flight;
    if (!flight) return;
    flight.time += seconds;
    const raw = Math.min(1, flight.time / flight.seconds);
    const t = raw < 0.5 ? 4 * raw ** 3 : 1 - (-2 * raw + 2) ** 3 / 2;
    const target = flight.fromTarget.clone().lerp(flight.toTarget, t);
    const distance = THREE.MathUtils.lerp(flight.fromDistance, flight.toDistance, t);
    if (!this.perspective) {
      this.camera.zoom = THREE.MathUtils.lerp(flight.fromZoom, flight.toZoom, t);
      this.camera.updateProjectionMatrix();
    }
    this.placeCamera(target, flight.theta, flight.phi, distance);
    if (raw >= 1) this.flight = null;
  }

  onKey(event, down) {
    if (isTyping(event) || event.ctrlKey || event.metaKey || event.altKey) return;
    const { keys } = this.options;
    const key = event.key.toLowerCase();
    if (down && key === keys.rotateLeft) this.rotate(-1);
    if (down && key === keys.rotateRight) this.rotate(1);
    if (keys.pan && ['w', 'a', 's', 'd'].includes(key)) {
      if (down) this.keys.add(key); else this.keys.delete(key);
    }
  }

  panFromKeys(seconds) {
    if (this.keys.size === 0) return;
    const scale = this.perspective
      ? (2 * Math.tan(THREE.MathUtils.degToRad(this.camera.fov) / 2) * this.currentSpherical().radius) / this.height
      : 1 / this.camera.zoom;
    const step = PAN_SPEED * this.height * seconds * scale;
    const right = new THREE.Vector3().setFromMatrixColumn(this.camera.matrix, 0);
    const up = new THREE.Vector3().setFromMatrixColumn(this.camera.matrix, 1);
    const move = new THREE.Vector3();
    if (this.keys.has('a')) move.addScaledVector(right, -step);
    if (this.keys.has('d')) move.addScaledVector(right, step);
    if (this.keys.has('w')) move.addScaledVector(up, step);
    if (this.keys.has('s')) move.addScaledVector(up, -step);
    this.camera.position.add(move);
    this.controls.target.add(move);
  }

  /** Screen position (CSS px inside the container) of a world point; `behind` is true when it is behind the camera. */
  project(worldPoint) {
    const point = worldPoint.clone().project(this.camera);
    return { x: ((point.x + 1) / 2) * this.width, y: ((1 - point.y) / 2) * this.height, behind: point.z > 1 };
  }

  /** Raycast hits under a pointer event inside `root` (default: the content root). */
  hits(event, root = this.content?.root) {
    if (!root) return [];
    const bounds = this.renderer.domElement.getBoundingClientRect();
    const pointer = new THREE.Vector2(
      ((event.clientX - bounds.left) / bounds.width) * 2 - 1,
      -((event.clientY - bounds.top) / bounds.height) * 2 + 1,
    );
    this.raycaster.setFromCamera(pointer, this.camera);
    const shown = (object) => {
      for (let current = object; current; current = current.parent) if (!current.visible) return false;
      return true;
    };
    // Raycasting ignores visibility, so parts of a hidden (not yet built) step would still be hit.
    return this.raycaster.intersectObject(root, true).filter((hit) => !hit.object.userData.ghosted && shown(hit.object));
  }

  /** Nearest part under a pointer event for which `test(object)` is true (default: has a hover label), or null. */
  pick(event, test) {
    for (const hit of this.hits(event)) {
      const found = findAncestor(hit.object, test);
      if (found) return found;
    }
    return null;
  }

  /** callback(seconds, rawSeconds) every frame; seconds is clamped to 0.1 s. Returns an unsubscribe function. */
  onFrame(callback) {
    this.frameCallbacks.push(callback);
    return () => { this.frameCallbacks = this.frameCallbacks.filter((entry) => entry !== callback); };
  }

  tick() {
    this.timer.update();
    const raw = this.timer.getDelta();
    const seconds = Math.min(raw, 0.1);
    this.panFromKeys(seconds);
    this.updateFlight(seconds);
    this.controls.update();
    this.content?.animate?.(seconds);
    for (const callback of this.frameCallbacks) callback(seconds, raw);
    this.render();
  }

  /** Render a content object at a fixed size and return a PNG data URL (lesson cards, chooser grids). */
  thumbnail(content, width, height) {
    const previous = { content: this.content, home: this.home };
    if (previous.content) previous.content.root.visible = false;
    this.scene.add(content.root);
    content.root.updateWorldMatrix(true, true);
    const view = this.viewFor(content);
    let camera;
    if (this.perspective) {
      camera = new THREE.PerspectiveCamera(this.camera.fov, width / height, 0.5, 20000);
      const distance = fitDistance(view.radius * 0.95, camera.fov, width / height);
      camera.position.copy(view.target).add(new THREE.Vector3().setFromSphericalCoords(distance, view.polar, view.azimuth));
    } else {
      camera = new THREE.OrthographicCamera(-width / 2, width / 2, height / 2, -height / 2, -5000, 5000);
      camera.position.copy(view.target).add(new THREE.Vector3().setFromSphericalCoords(ORTHO_DISTANCE, view.polar, view.azimuth));
      camera.zoom = fitZoom(view.radius * 0.95, width, height);
    }
    camera.lookAt(view.target);
    camera.updateProjectionMatrix();

    this.renderer.setSize(width, height, false);
    setEdgeResolution(width, height);
    this.content = content;
    this.home = view;
    this.fitShadow();
    this.render(this.scene, camera);
    const url = this.renderer.domElement.toDataURL('image/png');

    this.scene.remove(content.root);
    this.content = previous.content;
    this.home = previous.home;
    if (this.content) {
      this.content.root.visible = true;
      this.fitShadow();
    }
    this.resize();
    return url;
  }
}
