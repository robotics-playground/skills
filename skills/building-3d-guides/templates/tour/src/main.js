import '@fontsource/jetbrains-mono/400.css';
import '@fontsource/jetbrains-mono/500.css';
import '@fontsource/jetbrains-mono/700.css';
import '@fontsource/barlow/400.css';
import '@fontsource/barlow/600.css';
import '@fontsource/oswald/500.css';
import '@fontsource/oswald/600.css';
import '@core/core.css';
import './style.css';

import * as THREE from 'three';
import { Cutaway, sectionPlane } from '@core/cutaway.js';
import { bindKeys } from '@core/keys.js';
import { OrthoViews } from '@core/orthoViews.js';
import { attachQuality, setLowQualityPreference } from '@core/quality.js';
import { RENDER_MODES, RenderModes } from '@core/renderModes.js';
import { Selection } from '@core/selection.js';
import { Stage } from '@core/stage.js';
import { applyTheme, readThemeParam } from '@core/themes.js';
import { PARTS, WORKCELL } from './data/product.js';
import { SHOWS, SYSTEMS, VIEW_BUTTONS } from './data/sheet.js';
import { ArmSim } from './sim/arm.js';
import { formatViewState, parseViewState, SPEED } from './state/viewState.js';
import { DEFAULT_TOUR_THEME, extraCssVars, TOUR_THEMES, tourTheme } from './theme.js';
import { fromThree } from './three/frames.js';
import { buildTourScene } from './three/tourScene.js';
import { createLoader } from './ui/loader.js';
import * as ui from './ui/panels.js';

const scriptMs = performance.now(); // navigation start -> modules parsed and running
const $ = (id) => document.getElementById(id);
const nextFrame = () => new Promise((resolve) => requestAnimationFrame(() => resolve()));

// Camera angles of the VIEW buttons (degrees). Robot front = three +x, robot left = three -z.
const VIEW_ANGLES = {
  iso: { polar: 60, azimuth: 38 },
  front: { polar: 90, azimuth: 90 },
  side: { polar: 90, azimuth: 0 },
  top: { polar: 0.05, azimuth: -90 },
};
// Live mini views: FRONT looks at the robot's face, SIDE at its right side, TOP is the plan with the front up.
const ORTHO = {
  front: { dir: [1, 0, 0], up: [0, 1, 0] },
  side: { dir: [0, 0, 1], up: [0, 1, 0] },
  top: { dir: [0, 1, 0], up: [1, 0, 0] },
};

/** Page tokens + sheet tokens on :root and the material look; with `stage` also lights, tone mapping, environment. */
function applyPageTheme(id, stage) {
  const theme = applyTheme(tourTheme(id), { root: document.documentElement, stage, floor: false });
  for (const [name, value] of Object.entries(extraCssVars(theme))) document.documentElement.style.setProperty(name, value);
  return theme;
}

const loadFonts = (theme) => Promise.all([...new Set([theme.fonts.heading, theme.fonts.body, theme.fonts.mono])]
  .flatMap((family) => ['500', '700'].map((weight) => document.fonts.load(`${weight} 12px "${family}"`)))).catch(() => {});

async function start() {
  // Theme from `?theme=` (default drawing sheet) before anything is drawn: the loader is themed too.
  let theme = applyPageTheme(readThemeParam(location.search, DEFAULT_TOUR_THEME, TOUR_THEMES));
  ui.renderSheet();
  ui.renderColumns();
  ui.renderHelp();
  const loader = createLoader($('loader'));
  loader.expect(15);
  loader.step('SCRIPT MODULES · THREE r187', scriptMs);
  await nextFrame();

  let t = performance.now();
  await loadFonts(theme);
  loader.step(`FONTS · ${[...new Set(Object.values(theme.fonts))].join(' · ').toUpperCase()}`, performance.now() - t);

  const view = parseViewState(location.search);
  // Phones: labels crowd the small view, so they start off unless the address asks for them.
  if (!new URLSearchParams(location.search).has('on') && window.innerWidth < 820) view.on.delete('labels');
  t = performance.now();
  const stage = new Stage($('stage'), {
    look: theme.three.look,
    camera: 'orthographic',
    mouse: 'orbit',
    polar: [0.001, Math.PI / 2 + 0.12],
    keys: { rotateLeft: 'q', rotateRight: 'r', pan: false },
    view: VIEW_ANGLES.iso,
  });
  applyTheme(theme, { stage, floor: false }); // lights, tone mapping, environment (the bench is the floor)
  const quality = attachQuality(stage);
  loader.step('STAGE · ROOM ENVIRONMENT · PMREM · SHADOW MAP', performance.now() - t);
  await nextFrame();

  const sim = new ArmSim();
  const clock = { paused: false, speed: view.speed, low: quality.low };
  const content = await buildTourScene({ sim, clock, look: theme.scene, log: (name, ms) => loader.step(name, ms), yieldFrame: nextFrame });
  stage.setContent(content);

  t = performance.now();
  const modes = new RenderModes(content.root, theme.scene.modes);
  modes.setColors(theme.scene.modes); // shaded edges in their own ink
  let edgeCount = 0;
  content.root.traverse((object) => { if (object.userData.edges) edgeCount += 1; });
  loader.step(`RENDER MODES · INK EDGES ×${edgeCount}`, performance.now() - t);

  const cutaway = new Cutaway(stage.renderer, { plane: sectionPlane([0, 0, -1], 0), targets: content.sectionTargets });
  const orthos = new OrthoViews(stage.renderer, stage.scene, { background: theme.scene.ortho, everyFrames: quality.low ? 10 : 4 });
  for (const name of Object.keys(ORTHO)) orthos.addOrtho(name, document.querySelector(`[data-ortho="${name}"]`), ORTHO[name]);
  orthos.add('camera', $('cam-canvas'), content.wristCamera, {
    onRender: (before) => { content.gizmo.group.visible = !before; content.dims.group.visible = !before && view.on.has('dims'); },
  });

  t = performance.now();
  for (const mode of RENDER_MODES) {
    modes.set(mode);
    stage.renderer.compile(stage.scene, stage.camera);
  }
  loader.step('SHADERS · 3 RENDER MODES COMPILED', performance.now() - t);

  // ---- Selection, hover spec, labels -------------------------------------------------------------------
  const selection = new Selection(stage, { overlay: $('overlay') });
  const tip = $('spec-tip');
  let hovered = null;
  let dragging = null;

  const tipHtml = (object) => {
    const entry = PARTS[object.userData.ref];
    if (!entry) return `<b>${object.userData.label}</b>`;
    return `<b>${entry.name}</b><span>${entry.spec}</span><span>${entry.material.toUpperCase()} · ${entry.mass.value} ${entry.mass.unit.toUpperCase()}</span><em>SOURCE · ${entry.source.toUpperCase()}</em>`;
  };
  const placeTip = (event) => {
    const bounds = $('viewport').getBoundingClientRect();
    const x = Math.min(event.clientX - bounds.left + 16, bounds.width - 240);
    tip.style.left = `${Math.max(8, x)}px`;
    tip.style.top = `${event.clientY - bounds.top + 16}px`;
  };
  selection.onHover((object, event) => {
    hovered = object;
    if (!view.on.has('hover') || dragging) return;
    if (object) {
      selection.isolate(object);
      tip.innerHTML = tipHtml(object);
      tip.hidden = false;
      if (event) placeTip(event);
    } else {
      selection.restore();
      tip.hidden = true;
    }
  });
  stage.renderer.domElement.addEventListener('pointermove', (event) => { if (!tip.hidden) placeTip(event); });

  const labelLayer = $('labels');
  const labels = content.anchors.filter((entry) => entry.object).map((entry) => {
    const element = document.createElement('div');
    element.className = 'tag';
    element.innerHTML = `<span>${entry.text}</span>`;
    labelLayer.append(element);
    return { ...entry, element };
  });
  const world = new THREE.Vector3();
  const updateLabels = () => {
    if (labelLayer.hidden) return;
    for (const label of labels) {
      label.object.getWorldPosition(world).add(label.offset);
      const point = stage.project(world);
      label.element.style.transform = `translate(${point.x.toFixed(1)}px, ${point.y.toFixed(1)}px)`;
      label.element.hidden = point.behind;
    }
  };

  // ---- State: toggles, render mode, view, URL ----------------------------------------------------------
  let urlTimer = null;
  const writeUrl = () => {
    clearTimeout(urlTimer);
    urlTimer = setTimeout(() => {
      try {
        history.replaceState(history.state, '', `${location.pathname}${formatViewState(view, location.search)}${location.hash}`);
      } catch { /* sandboxed frame: the view works, it is only not shareable */ }
    }, 250);
  };
  const sync = () => {
    ui.syncToggles(view.on, view.mode, { low: quality.low });
    writeUrl();
  };

  const setToggle = (id, on) => {
    if (id === 'section' || id === 'hover') selection.restore();
    switch (id) {
      case 'power': sim.setPower(on); break;
      case 'gripper': sim.setGripper(on); break;
      case 'camera': sim.state.camera = on; break;
      case 'led': sim.state.led = on; break;
      case 'demo': if (on) sim.startDemo(); else sim.stopDemo(); break;
      case 'labels': labelLayer.hidden = !on; break;
      case 'dims': content.dims.group.visible = on; break;
      case 'explode': content.exploder.set(on); break;
      case 'hover': if (!on) tip.hidden = true; break;
      case 'section': cutaway.enable(on); break;
      default: break;
    }
    if (on) view.on.add(id); else view.on.delete(id);
    if (id === 'power' && !on) view.on.delete('demo');
    if (id === 'demo' && on) view.on.add('power');
    $('cam-canvas').hidden = !view.on.has('camera');
    $('cam-off').hidden = view.on.has('camera');
    sync();
  };
  const toggle = (id) => setToggle(id, !view.on.has(id));

  const setMode = (mode) => {
    selection.restore();
    modes.set(mode);
    cutaway.reapply();
    view.mode = mode;
    if (hovered && view.on.has('hover')) selection.isolate(hovered);
    sync();
  };

  let flight = null;
  const setView = (name, { instant = false } = {}) => {
    const spherical = stage.currentSpherical();
    const to = VIEW_ANGLES[name];
    let fromAzimuth = THREE.MathUtils.radToDeg(spherical.theta);
    const toAzimuth = to.azimuth;
    while (fromAzimuth - toAzimuth > 180) fromAzimuth -= 360;
    while (toAzimuth - fromAzimuth > 180) fromAzimuth += 360;
    flight = {
      time: instant ? 1 : 0,
      from: { polar: THREE.MathUtils.radToDeg(spherical.phi), azimuth: fromAzimuth, target: stage.controls.target.clone() },
      to: { ...to, target: stage.home.target.clone() },
      radius: spherical.radius,
    };
    view.view = name;
    ui.syncView(name);
    sync();
  };
  stage.onFrame((seconds) => {
    if (!flight) return;
    flight.time = Math.min(1, flight.time + seconds / 0.65);
    const k = flight.time < 0.5 ? 4 * flight.time ** 3 : 1 - (-2 * flight.time + 2) ** 3 / 2;
    const polar = THREE.MathUtils.lerp(flight.from.polar, flight.to.polar, k);
    const azimuth = THREE.MathUtils.lerp(flight.from.azimuth, flight.to.azimuth, k);
    const target = flight.from.target.clone().lerp(flight.to.target, k);
    stage.placeCamera(target, THREE.MathUtils.degToRad(azimuth), THREE.MathUtils.degToRad(polar), flight.radius);
    if (flight.time >= 1) flight = null;
  });

  const setLow = (on) => {
    quality.setLow(on);
    setLowQualityPreference(on);
    orthos.everyFrames = on ? 10 : 4;
    clock.low = on;
    sync();
  };

  const setSpeed = (value) => {
    clock.speed = Math.min(SPEED.max, Math.max(SPEED.min, value));
    view.speed = clock.speed;
    $('speed').value = String(clock.speed);
    $('speed-value').textContent = `${clock.speed.toFixed(2)}×`;
    sync();
  };
  const setPaused = (paused) => {
    clock.paused = paused;
    $('pause').textContent = paused ? '▶' : '❚❚';
    $('pause').classList.toggle('on', paused);
    $('pause').setAttribute('aria-label', paused ? 'Run' : 'Pause');
  };

  const sendTarget = (point) => {
    if (sim.state.demo) setToggle('demo', false);
    if (!sim.state.power) setToggle('power', true);
    const result = sim.setTarget(point);
    view.target = { ...point };
    writeUrl();
    return result;
  };
  const nudge = (dx, dy, dz) => {
    const target = sim.state.target;
    sendTarget({ x: target.x + dx, y: target.y + dy, z: target.z + dz });
  };

  // ---- Pointer: drag the target gizmo, click the mat ---------------------------------------------------
  const canvas = stage.renderer.domElement;
  const raycaster = new THREE.Raycaster();
  const pointer = new THREE.Vector2();
  const rayFrom = (event) => {
    const bounds = canvas.getBoundingClientRect();
    pointer.set(((event.clientX - bounds.left) / bounds.width) * 2 - 1, -((event.clientY - bounds.top) / bounds.height) * 2 + 1);
    raycaster.setFromCamera(pointer, stage.camera);
    return raycaster;
  };
  let downAt = null;
  canvas.addEventListener('pointerdown', (event) => {
    downAt = { x: event.clientX, y: event.clientY, button: event.button };
    if (event.button !== 0) return;
    if (rayFrom(event).intersectObject(content.gizmo.handle, false).length === 0) return;
    const anchor = content.gizmo.handle.position.clone();
    let plane;
    if (event.shiftKey) {
      const facing = stage.camera.getWorldDirection(new THREE.Vector3()).setY(0);
      if (facing.lengthSq() < 1e-6) facing.set(0, 0, 1);
      plane = new THREE.Plane().setFromNormalAndCoplanarPoint(facing.normalize().negate(), anchor);
    } else {
      plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -anchor.y);
    }
    dragging = { plane, vertical: event.shiftKey, start: fromThree(anchor) };
    stage.controls.enabled = false;
    canvas.setPointerCapture(event.pointerId);
    selection.restore();
    tip.hidden = true;
  }, { capture: true });
  canvas.addEventListener('pointermove', (event) => {
    if (!dragging) return;
    const hit = rayFrom(event).ray.intersectPlane(dragging.plane, new THREE.Vector3());
    if (!hit) return;
    const point = fromThree(hit);
    const target = dragging.vertical
      ? { x: dragging.start.x, y: dragging.start.y, z: Math.max(0, point.z) }
      : { x: point.x, y: point.y, z: dragging.start.z };
    sendTarget(target);
  });
  canvas.addEventListener('pointerup', (event) => {
    const wasDragging = Boolean(dragging);
    if (dragging) {
      dragging = null;
      stage.controls.enabled = true;
      canvas.releasePointerCapture?.(event.pointerId);
    }
    const moved = downAt ? Math.hypot(event.clientX - downAt.x, event.clientY - downAt.y) : 99;
    const button = downAt?.button;
    downAt = null;
    if (wasDragging || moved > 5 || button !== 0) return;
    if (stage.pick(event)) return; // a part: Selection shows brackets + name
    const surface = stage.hits(event).find((hit) => hit.object.userData.surface);
    if (!surface) return;
    const point = fromThree(surface.point);
    sendTarget({ x: point.x, y: point.y, z: WORKCELL.block.size / 2 + 20 });
  });

  // ---- Buttons and keys --------------------------------------------------------------------------------
  document.addEventListener('click', (event) => {
    const button = event.target.closest('button');
    if (!button) return;
    if (button.dataset.toggle) toggle(button.dataset.toggle);
    if (button.dataset.mode) setMode(button.dataset.mode);
    if (button.dataset.view) setView(button.dataset.view);
    if (button.dataset.action === 'home') { if (sim.state.demo) setToggle('demo', false); sim.home(); view.target = null; writeUrl(); }
    if (button.dataset.action === 'low') setLow(!quality.low);
    if (button.dataset.drawerTab) $('sheet').dataset.drawer = $('sheet').dataset.drawer === button.dataset.drawerTab ? 'none' : button.dataset.drawerTab;
    if (button.id === 'pause') setPaused(!clock.paused);
    if (button.id === 'help-button') $('help').hidden = false;
    if (button.id === 'help-close') $('help').hidden = true;
  });
  $('help').addEventListener('click', (event) => { if (event.target === $('help')) $('help').hidden = true; });
  $('speed').addEventListener('input', (event) => setSpeed(Number(event.target.value)));

  const keys = {
    h: () => { if (sim.state.demo) setToggle('demo', false); sim.home(); view.target = null; writeUrl(); },
    ' ': () => setPaused(!clock.paused),
    '[': () => setSpeed(clock.speed - 0.25),
    ']': () => setSpeed(clock.speed + 0.25),
    '?': () => { $('help').hidden = !$('help').hidden; },
    escape: () => { $('help').hidden = true; selection.select(null); selection.restore(); },
    f2: () => setLow(!quality.low),
    t: () => switchTheme(TOUR_THEMES[(TOUR_THEMES.indexOf(theme.id) + 1) % TOUR_THEMES.length]),
    arrowup: (event) => (event.shiftKey ? nudge(0, 0, 10) : nudge(10, 0, 0)),
    arrowdown: (event) => (event.shiftKey ? nudge(0, 0, -10) : nudge(-10, 0, 0)),
    arrowleft: () => nudge(0, 10, 0),
    arrowright: () => nudge(0, -10, 0),
  };
  for (const item of [...SYSTEMS, ...SHOWS]) keys[item.key] = () => toggle(item.id);
  keys['1'] = () => setMode('shaded');
  keys['2'] = () => setMode('line');
  keys['3'] = () => setMode('xray');
  for (const item of VIEW_BUTTONS) keys[item.key] = () => setView(item.id);
  bindKeys(keys);

  // ---- Style picker: live theme switch -----------------------------------------------------------------
  // Every tour theme is physical, so nothing is rebuilt: page tokens, stage look, render-mode colours, mini-view
  // paper and the bench, mat, dimensions and gizmo change in place. Sim, view, mode, toggles and demo keep going.
  const picker = $('theme-picker');
  picker.innerHTML = TOUR_THEMES.map((id) => `<option value="${id}">${tourTheme(id).short.toUpperCase()}</option>`).join('');
  picker.value = theme.id;
  let switching = false;
  const switchTheme = async (id) => {
    if (switching || id === theme.id || !TOUR_THEMES.includes(id)) return;
    switching = true;
    const next = tourTheme(id);
    await loadFonts(next);
    selection.restore(); // material swappers undone in order, redone after (README "Rules")
    theme = applyPageTheme(next.id, stage);
    stage.setLowQuality(quality.low);
    content.setLook(theme.scene);
    modes.setColors(theme.scene.modes);
    modes.refresh();
    cutaway.reapply();
    content.dims.group.visible = view.on.has('dims');
    orthos.background.set(theme.scene.ortho);
    if (hovered && view.on.has('hover')) selection.isolate(hovered);
    picker.value = theme.id;
    try { // ?theme= kept by formatViewState (it keeps unknown parameters)
      const url = new URL(location.href);
      url.searchParams.set('theme', theme.id);
      history.replaceState(history.state, '', url);
    } catch { /* sandboxed frame: the switch still works */ }
    switching = false;
  };
  picker.addEventListener('change', () => {
    switchTheme(picker.value);
    picker.blur(); // keys go back to the tour
  });

  // ---- Apply the URL state -----------------------------------------------------------------------------
  modes.set(view.mode);
  for (const id of ['power', 'gripper', 'camera', 'led', 'labels', 'dims', 'explode', 'hover', 'section']) setToggle(id, view.on.has(id));
  if (view.target && view.on.has('power')) sim.setTarget(view.target);
  if (view.on.has('demo')) setToggle('demo', true);
  setSpeed(view.speed);
  setView(view.view, { instant: true });
  sync();

  // ---- Per frame: sim-owned toggles, telemetry, readouts, mini views ------------------------------------
  let panelClock = 0;
  let fitClock = 0;
  const armBox = new THREE.Box3();
  const scaleSteps = [10, 20, 50, 100, 200, 500];
  stage.onFrame((seconds) => {
    updateLabels();
    fitClock += 1;
    if (fitClock % 12 === 1) {
      armBox.setFromObject(content.armRoot);
      const frames = orthos.fit(armBox);
      const size = armBox.getSize(new THREE.Vector3());
      const dims = { front: `W ${size.z.toFixed(0)} · H ${size.y.toFixed(0)}`, side: `L ${size.x.toFixed(0)} · H ${size.y.toFixed(0)}`, top: `${size.x.toFixed(0)} × ${size.z.toFixed(0)}` };
      for (const name of Object.keys(frames)) document.querySelector(`[data-ortho-dims="${name}"]`).textContent = dims[name];
    }
    orthos.render();

    panelClock += seconds;
    if (panelClock < 0.08) return;
    panelClock = 0;
    const s = sim.state;
    let changed = false;
    const reconcile = (id, value) => {
      if (view.on.has(id) === value) return;
      if (value) view.on.add(id); else view.on.delete(id);
      changed = true;
    };
    reconcile('power', s.power);
    reconcile('gripper', s.gripperClosed);
    reconcile('demo', Boolean(s.demo));
    if (changed) sync();
    ui.renderTelemetry(sim.telemetry(), s.note, s.reachable, s.demo ? s.demo.label() : '');
    const note = $('note');
    note.hidden = s.reachable;
    if (!s.reachable) note.textContent = `TARGET REJECTED · ${s.note}`;

    const spherical = stage.currentSpherical();
    const zoom = stage.camera.zoom;
    const tcp = s.tcp;
    $('readout').textContent = `AZ ${((THREE.MathUtils.radToDeg(spherical.theta) + 360) % 360).toFixed(0)}° · EL ${(90 - THREE.MathUtils.radToDeg(spherical.phi)).toFixed(0)}° · ZOOM ${zoom.toFixed(2)} PX/MM · MODE ${view.mode.toUpperCase()} · TCP ${tcp.x.toFixed(0)} / ${tcp.y.toFixed(0)} / ${tcp.z.toFixed(0)} MM`;
    const length = scaleSteps.find((step) => step * zoom >= 70) ?? 500;
    $('scale-bar').style.width = `${(length * zoom).toFixed(0)}px`;
    $('scale-bar-label').textContent = `0 · ${length / 2} · ${length} MM`;
    $('scale-text').textContent = `SCALE 1:${(1 / (zoom * 0.2646)).toFixed(1)} (SCREEN)`;
  });

  t = performance.now();
  await nextFrame();
  loader.step('FIRST FRAME', performance.now() - t);
  loader.done();
  window.__tour = { stage, sim, view, modes, cutaway, content, setMode, setView, setToggle, sendTarget, switchTheme, get theme() { return theme.id; } };
}

start().catch((error) => {
  console.error(error);
  const loader = $('loader');
  loader.hidden = false;
  loader.insertAdjacentHTML('beforeend', `<p class="loader-error">BUILD FAILED · ${String(error.message ?? error).toUpperCase()}</p>`);
});
