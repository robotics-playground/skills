import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { OutlineEffect } from 'three/addons/effects/OutlineEffect.js';
import { noOutline, setEdgeResolution } from './toon.js';

const DEFAULT_POLAR = THREE.MathUtils.degToRad(56);
const DEFAULT_AZIMUTH = THREE.MathUtils.degToRad(-32);
const ROTATE_STEP = THREE.MathUtils.degToRad(15);
const PAN_SPEED = 0.6;

export class Stage {
  constructor(container) {
    this.container = container;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    container.appendChild(this.renderer.domElement);
    this.outline = new OutlineEffect(this.renderer, { defaultThickness: 0.0032, defaultColor: [0.11, 0.14, 0.2] });

    this.scene = new THREE.Scene();
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0xeadfcd, 1.4));
    this.sun = new THREE.DirectionalLight(0xffffff, 2.0);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.radius = 6;
    this.sun.shadow.bias = -0.0005;
    this.scene.add(this.sun, this.sun.target);

    this.ground = new THREE.Mesh(new THREE.PlaneGeometry(4000, 4000), noOutline(new THREE.ShadowMaterial({ opacity: 0.13 })));
    this.ground.rotation.x = -Math.PI / 2;
    this.ground.receiveShadow = true;
    this.ground.raycast = () => {};
    this.scene.add(this.ground);

    this.camera = new THREE.OrthographicCamera(-1, 1, 1, -1, -5000, 5000);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.mouseButtons = { LEFT: THREE.MOUSE.PAN, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.ROTATE };
    this.controls.touches = { ONE: THREE.TOUCH.PAN, TWO: THREE.TOUCH.DOLLY_ROTATE };
    this.controls.screenSpacePanning = true;
    this.controls.enableDamping = true;
    this.controls.minPolarAngle = 0.25;
    // Orbit can go under the board to show the solder-side wiring.
    this.controls.maxPolarAngle = Math.PI - 0.25;

    this.content = null;
    this.frameCallbacks = [];
    this.timer = new THREE.Timer();
    this.raycaster = new THREE.Raycaster();
    this.keys = new Set();

    this.resize();
    new ResizeObserver(() => this.resize()).observe(container);
    window.addEventListener('keydown', (event) => this.onKey(event, true));
    window.addEventListener('keyup', (event) => this.onKey(event, false));
    this.renderer.setAnimationLoop(() => this.tick());
  }

  get width() { return this.container.clientWidth || 1; }
  get height() { return this.container.clientHeight || 1; }

  resize() {
    const { width, height } = this;
    this.renderer.setSize(width, height, false);
    this.renderer.domElement.style.width = `${width}px`;
    this.renderer.domElement.style.height = `${height}px`;
    Object.assign(this.camera, { left: -width / 2, right: width / 2, top: height / 2, bottom: -height / 2 });
    this.camera.updateProjectionMatrix();
    setEdgeResolution(width, height);
  }

  /** Show a lesson scene: { root, view: { target, radius }, animate(seconds) }. */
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
    const target = content.view?.target ? new THREE.Vector3(...content.view.target) : sphere.center.clone();
    const radius = content.view?.radius ?? sphere.radius;
    const polar = content.view?.polar ? THREE.MathUtils.degToRad(content.view.polar) : DEFAULT_POLAR;
    const azimuth = content.view?.azimuth !== undefined ? THREE.MathUtils.degToRad(content.view.azimuth) : DEFAULT_AZIMUTH;
    return { target, radius, sphere, polar, azimuth };
  }

  zoomToFit(radius, width = this.width, height = this.height) {
    return Math.min(width, height) / (2 * radius);
  }

  resetView() {
    const { target, radius, polar, azimuth } = this.home;
    this.placeCamera(target, azimuth, polar);
    this.camera.zoom = this.zoomToFit(radius);
    this.controls.minZoom = this.camera.zoom * 0.4;
    this.controls.maxZoom = this.camera.zoom * 8;
    this.camera.updateProjectionMatrix();
    this.fitShadow();
  }

  placeCamera(target, azimuth, polar) {
    const offset = new THREE.Vector3().setFromSphericalCoords(1000, polar, azimuth);
    this.controls.target.copy(target);
    this.camera.position.copy(target).add(offset);
    this.camera.lookAt(target);
    this.controls.update();
  }

  fitShadow() {
    const { sphere } = this.home;
    const reach = sphere.radius * 1.4;
    const shadowCamera = this.sun.shadow.camera;
    Object.assign(shadowCamera, { left: -reach, right: reach, top: reach, bottom: -reach, near: 1, far: reach * 8 });
    shadowCamera.updateProjectionMatrix();
    this.sun.position.copy(sphere.center).add(new THREE.Vector3(-0.5, 1.6, 0.9).normalize().multiplyScalar(reach * 3));
    this.sun.target.position.copy(sphere.center);
    this.ground.position.y = new THREE.Box3().setFromObject(this.content.root).min.y - 0.01;
  }

  rotate(direction) {
    const spherical = new THREE.Spherical().setFromVector3(this.camera.position.clone().sub(this.controls.target));
    this.placeCamera(this.controls.target.clone(), spherical.theta + direction * ROTATE_STEP, spherical.phi);
  }

  /** Mirror the camera to the other side of the board: top view to bottom view and back. */
  flip() {
    const spherical = new THREE.Spherical().setFromVector3(this.camera.position.clone().sub(this.controls.target));
    this.placeCamera(this.controls.target.clone(), spherical.theta, Math.PI - spherical.phi);
    return spherical.phi < Math.PI / 2;
  }

  zoomBy(factor) {
    this.camera.zoom = THREE.MathUtils.clamp(this.camera.zoom * factor, this.controls.minZoom, this.controls.maxZoom);
    this.camera.updateProjectionMatrix();
  }

  onKey(event, down) {
    if (event.target.closest?.('input, textarea, select, [contenteditable]')) return;
    const key = event.key.toLowerCase();
    if (down && key === 'q') this.rotate(-1);
    if (down && key === 'e') this.rotate(1);
    if (['w', 'a', 's', 'd'].includes(key)) {
      if (down) this.keys.add(key); else this.keys.delete(key);
    }
  }

  panFromKeys(seconds) {
    if (this.keys.size === 0) return;
    const step = (PAN_SPEED * this.height * seconds) / this.camera.zoom;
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

  /** Screen position (CSS px inside the container) of a world point. */
  project(worldPoint) {
    const point = worldPoint.clone().project(this.camera);
    return { x: ((point.x + 1) / 2) * this.width, y: ((1 - point.y) / 2) * this.height };
  }

  /** Labelled part under a pointer event, or null. */
  pick(event) {
    if (!this.content) return null;
    const bounds = this.renderer.domElement.getBoundingClientRect();
    const pointer = new THREE.Vector2(
      ((event.clientX - bounds.left) / bounds.width) * 2 - 1,
      -((event.clientY - bounds.top) / bounds.height) * 2 + 1,
    );
    this.raycaster.setFromCamera(pointer, this.camera);
    for (const hit of this.raycaster.intersectObject(this.content.root, true)) {
      let object = hit.object;
      while (object && !object.userData.label) object = object.parent;
      if (object) return object;
    }
    return null;
  }

  onFrame(callback) {
    this.frameCallbacks.push(callback);
  }

  tick() {
    this.timer.update();
    const seconds = Math.min(this.timer.getDelta(), 0.1);
    this.panFromKeys(seconds);
    this.controls.update();
    this.content?.animate?.(seconds);
    for (const callback of this.frameCallbacks) callback(seconds);
    this.outline.render(this.scene, this.camera);
  }

  /** Render a content object at a fixed size and return a PNG data URL. */
  thumbnail(content, width, height) {
    const previous = { content: this.content, home: this.home };
    if (previous.content) previous.content.root.visible = false;
    this.scene.add(content.root);
    content.root.updateWorldMatrix(true, true);
    const view = this.viewFor(content);
    const camera = new THREE.OrthographicCamera(-width / 2, width / 2, height / 2, -height / 2, -5000, 5000);
    camera.position.copy(view.target).add(new THREE.Vector3().setFromSphericalCoords(1000, view.polar, view.azimuth));
    camera.lookAt(view.target);
    camera.zoom = this.zoomToFit(view.radius * 0.95, width, height);
    camera.updateProjectionMatrix();

    this.renderer.setSize(width, height, false);
    setEdgeResolution(width, height);
    this.content = content;
    this.home = view;
    this.fitShadow();
    this.outline.render(this.scene, camera);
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
