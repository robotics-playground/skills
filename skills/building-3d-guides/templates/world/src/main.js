import '@fontsource/inter/400.css';
import '@fontsource/inter/500.css';
import '@fontsource/inter/600.css';
import '@fontsource/inter/700.css';
import '@fontsource/inter/800.css';
import '@fontsource/barlow/400.css';
import '@fontsource/barlow/600.css';
import '@fontsource/barlow/700.css';
import '@fontsource/barlow-semi-condensed/600.css';
import '@fontsource/barlow-semi-condensed/700.css';
import '@core/core.css';
import './style.css';

import * as THREE from 'three';
import { icon } from '@core/icons.js';
import { bindKeys } from '@core/keys.js';
import { attachQuality, setLowQualityPreference } from '@core/quality.js';
import { Selection } from '@core/selection.js';
import { Stage } from '@core/stage.js';
import { applyTheme, readThemeParam } from '@core/themes.js';
import { queryParam, readUrlState, writeUrlState } from '@core/urlState.js';
import { advance, createState, createWorld, poseAt } from './sim/fleetSim.js';
import { deriveView, jobCode, ROBOT_STATUS } from './sim/selectors.js';
import { DEFAULT_WORLD_THEME, extraCssVars, WORLD_THEMES, worldTheme } from './theme.js';
import { PALETTE, usePalette } from './three/palette.js';
import { buildWorldScene } from './three/worldScene.js';
import { createInspector, createKpis, createOpsTable, createTracker, parseRef } from './ui/panels.js';
import { createTopbar } from './ui/topbar.js';

const $ = (id) => document.getElementById(id);
const SPEEDS = [1, 2, 4];
const UI_INTERVAL = 0.1; // s between panel updates
// Shareable view: #<site>&sel=robot:A-02 (core urlState).
const URL_SCHEMA = {
  site: { type: 'string', default: 'A', primary: true },
  sel: { type: 'string', default: '' },
};
const KEYS = [
  ['/', 'Search robots, jobs, zones'], ['1 · 2', 'Assembly Hall A · Parts Store B'], ['Space', 'Pause / run the simulation'],
  ['.', 'Simulation speed 1× · 2× · 4×'], ['+ · −', 'Zoom in · out'], ['Q · R', 'Rotate left · right'], ['W A S D', 'Pan'],
  ['H', 'Home view of the site'], ['F', 'Fly to the selection'], ['L', 'Low quality on / off'], ['T', 'Next visual style'],
  ['Esc', 'Clear selection, close menus'], ['?', 'This help'],
];

// ---------------------------------------------------------------- data + simulation

const world = createWorld();
const state = createState(world, queryParam('seed') ?? 'fleet-floor');
advance(world, state, 180, 2000); // start with a floor that is already busy (deterministic warm-up)

const app = { siteId: 'A', selected: null, tab: 'robots', paused: false, speed: 1, follow: null };
const fromUrl = readUrlState(URL_SCHEMA);
if (world.SITES.some((site) => site.id === fromUrl.site)) app.siteId = fromUrl.site;

// ---------------------------------------------------------------- theme

/** Page tokens + shell tokens on :root, and the 3D palette. Before any part is built (materials pick the look). */
function applyPageTheme(id, stage) {
  const theme = applyTheme(worldTheme(id), { root: document.documentElement, stage });
  for (const [name, value] of Object.entries(extraCssVars(theme))) document.documentElement.style.setProperty(name, value);
  usePalette(theme.id);
  return theme;
}

const loadFonts = (theme) => Promise.all([
  document.fonts.load(`700 16px "${theme.fonts.heading}"`),
  document.fonts.load(`400 14px "${theme.fonts.body}"`),
  document.fonts.load(`600 14px "${theme.fonts.body}"`),
]).catch(() => {});

/** Keep the theme in the address (?theme=) without a history entry; the hash (site, selection) stays. */
function writeThemeParam(id) {
  try {
    const url = new URL(location.href);
    url.searchParams.set('theme', id);
    history.replaceState(history.state, '', url);
  } catch {
    // Sandboxed frames can block history; the switch still works.
  }
}

let theme = applyPageTheme(readThemeParam(location.search, DEFAULT_WORLD_THEME, WORLD_THEMES));

// ---------------------------------------------------------------- stage + scene

const stage = new Stage($('stage'), {
  camera: 'perspective', fov: 30, mouse: 'pan', look: theme.three.look, polar: [0.3, 1.22], view: { polar: 54, azimuth: 24 },
  ground: true, // shadow catcher: shows under the topo floor of the map theme, hidden under the yard ground otherwise
});
applyTheme(theme, { stage }); // lights, tone mapping, environment, outline, floor
stage.controls.screenSpacePanning = false; // pan over the floor like a map
stage.scene.fog = new THREE.Fog(PALETTE.background, ...PALETTE.fog);

let scene = buildWorldScene(world, state);
/** Show a built world without moving the camera (the home view is site A; the camera stays where it is). */
function mountScene(next, { keepCamera = false } = {}) {
  const position = stage.camera.position.clone();
  const target = stage.controls.target.clone();
  stage.setContent(next);
  stage.controls.minDistance = 3;
  stage.controls.maxDistance = 150;
  if (keepCamera) {
    stage.camera.position.copy(position);
    stage.controls.target.copy(target);
    stage.controls.update();
  }
}
mountScene(scene);
const quality = attachQuality(stage);
scene.setLowQuality(quality.low);

/** Shadow camera tight around one site, so shadows stay crisp (the world is wide). */
function fitSun(siteId) {
  const { center, radius } = scene.sites.get(siteId);
  const reach = radius * 1.2;
  const shadow = stage.sun.shadow.camera;
  Object.assign(shadow, { left: -reach, right: reach, top: reach, bottom: -reach, near: 1, far: reach * 8 });
  shadow.updateProjectionMatrix();
  stage.sun.position.copy(center).add(new THREE.Vector3(-0.45, 1.5, 0.8).normalize().multiplyScalar(reach * 3));
  stage.sun.target.position.copy(center);
  stage.sun.shadow.radius = 5;
}

// ---------------------------------------------------------------- selection

const selection = new Selection(stage, {
  overlay: $('selection'),
  tooltip: $('tooltip'),
  test: (object) => Boolean(object.userData.entityId),
});

const siteOf = (ref) => {
  const parsed = parseRef(ref);
  if (!parsed) return null;
  if (parsed.kind === 'site') return parsed.id;
  if (parsed.kind === 'robot') return state.robots.find((robot) => robot.id === parsed.id)?.site ?? null;
  if (parsed.kind === 'zone') return world.zones.get(parsed.id)?.site ?? null;
  if (parsed.kind === 'job') return state.jobs.find((job) => job.id === Number(parsed.id))?.site ?? null;
  return null;
};

const robotOf = (ref) => {
  const parsed = parseRef(ref);
  if (parsed?.kind === 'robot') return state.robots.find((robot) => robot.id === parsed.id) ?? null;
  if (parsed?.kind === 'job') {
    const job = state.jobs.find((candidate) => candidate.id === Number(parsed.id));
    if (job?.robotId && job.status !== 'done') return state.robots.find((robot) => robot.id === job.robotId);
  }
  return null;
};

/** 3D object that stands for a selection key (a job shows its robot, or its pick zone while queued). */
function objectFor(ref) {
  const parsed = parseRef(ref);
  if (!parsed || parsed.kind === 'site') return null;
  if (parsed.kind === 'job') {
    const robot = robotOf(ref);
    if (robot) return scene.objects.get(`robot:${robot.id}`);
    const job = state.jobs.find((candidate) => candidate.id === Number(parsed.id));
    return job ? scene.objects.get(`zone:${job.status === 'done' ? job.to : job.from}`) : null;
  }
  return scene.objects.get(ref) ?? null;
}

function tagText(ref) {
  const parsed = parseRef(ref);
  if (!parsed) return '';
  if (parsed.kind === 'robot') {
    const robot = state.robots.find((candidate) => candidate.id === parsed.id);
    return `${robot.id} · ${ROBOT_STATUS[robot.mode].label}`;
  }
  if (parsed.kind === 'job') return `${jobCode(parsed.id)} · ${robotOf(ref)?.id ?? 'waiting'}`;
  if (parsed.kind === 'zone') {
    const zone = world.zones.get(parsed.id);
    const z = state.zones[zone.id];
    if (zone.kind === 'charger') return `${zone.name} · ${z.robotId ?? 'free'}`;
    if (zone.capacity) return `${zone.name} · ${z.totes}/${zone.capacity}`;
    return zone.name;
  }
  return '';
}

function writeUrl() {
  writeUrlState({ site: app.siteId, sel: app.selected ?? '' }, URL_SCHEMA);
}

function flyToSite(siteId) {
  const { center, radius } = scene.sites.get(siteId);
  app.follow = null;
  stage.flyTo(center, { radius, seconds: 1.1 });
}

function setSite(siteId, { fly = true } = {}) {
  if (!scene.sites.has(siteId)) return;
  const changed = siteId !== app.siteId;
  app.siteId = siteId;
  fitSun(siteId);
  if (changed && app.selected && siteOf(app.selected) !== siteId) select(null, { fly: false });
  if (fly) flyToSite(siteId);
  writeUrl();
  renderPanels(true);
}

let lastFollow = null;

/** One way in for every selection: 3D click, table row, search, inspector link, alert, URL. */
function select(ref, { fly = true } = {}) {
  if (ref && !siteOf(ref)) ref = null;
  const parsed = parseRef(ref);
  if (parsed?.kind === 'site') {
    app.selected = null;
    if (parsed.id !== app.siteId) setSite(parsed.id, { fly });
    else if (fly) flyToSite(parsed.id);
    ref = null;
  } else if (ref) {
    const site = siteOf(ref);
    if (site !== app.siteId) setSite(site, { fly: false });
  }
  app.selected = ref;
  $('tooltip').hidden = true;
  const object = objectFor(ref);
  selection.select(object, { silent: true });
  const robot = robotOf(ref);
  const job = parsed?.kind === 'job' ? Number(parsed.id) : robot?.jobId ?? null;
  scene.showRoute(robot?.id ?? null);
  scene.showPins(job);
  app.follow = null;
  if (fly && object) {
    if (robot) {
      const pose = poseAt(world, state, robot);
      stage.flyTo(new THREE.Vector3(pose.x, 0.3, pose.z), { radius: 5.5, seconds: 0.9 });
      app.follow = robot.id;
      lastFollow = [pose.x, pose.z];
    } else {
      const sphere = new THREE.Box3().setFromObject(object).getBoundingSphere(new THREE.Sphere());
      stage.flyTo(sphere.center, { radius: Math.max(4, sphere.radius * 1.4), seconds: 0.9 });
    }
  }
  writeUrl();
  renderPanels(true);
}

selection.onSelect((object) => {
  const ref = object?.userData.entityId ?? null;
  if (!ref) {
    select(null, { fly: false });
    return;
  }
  // A click on the floor of the site in view only clears the selection; other things fly the camera.
  select(ref, { fly: ref !== `site:${app.siteId}` });
});
stage.controls.addEventListener('start', () => { app.follow = null; });

function focus() {
  if (app.selected) select(app.selected);
  else flyToSite(app.siteId);
}

// ---------------------------------------------------------------- panels

const actions = {
  state: () => state,
  select: (ref) => select(ref),
  setSite: (id) => setSite(id),
  setTab: (tab) => {
    app.tab = tab;
    renderPanels(true);
  },
  focus,
  togglePause: () => {
    app.paused = !app.paused;
    renderPanels(true);
  },
  cycleSpeed: () => {
    app.speed = SPEEDS[(SPEEDS.indexOf(app.speed) + 1) % SPEEDS.length];
    renderPanels(true);
  },
};

const topbar = createTopbar(world, actions);
const kpis = createKpis($('kpis'));
const inspector = createInspector($('inspector'), world, actions);
const tracker = createTracker($('tracker'), world, actions);
const table = createOpsTable({ tabs: $('tabs'), thead: $('thead'), tbody: $('tbody'), siteLabel: $('ops-site') }, actions);

/** The job the tracker follows: the selected job, the selected robot's job, else the newest active job of the site. */
function trackedJob() {
  const parsed = parseRef(app.selected);
  if (parsed?.kind === 'job') return { job: state.jobs.find((job) => job.id === Number(parsed.id)) ?? null, auto: false };
  const robot = robotOf(app.selected);
  if (robot?.jobId) return { job: state.jobs.find((job) => job.id === robot.jobId), auto: false };
  const open = state.jobs.filter((job) => job.site === app.siteId && job.status !== 'done' && job.status !== 'queued');
  return { job: open[open.length - 1] ?? state.jobs.filter((job) => job.site === app.siteId).at(-1) ?? null, auto: true };
}

let sinceRender = 0;
function renderPanels(force = false) {
  if (!force && sinceRender < UI_INTERVAL) return;
  sinceRender = 0;
  const view = deriveView(world, state, app.siteId); // computed once; every panel reads this
  topbar.render(view, app);
  kpis.render(view);
  inspector.render(view, state, app.selected);
  const { job, auto } = trackedJob();
  tracker.render(view, state, job, auto);
  table.render(view, app.tab, app.selected);
  if (app.selected) {
    const tag = $('selection').querySelector('.sel-tag');
    if (tag) tag.textContent = tagText(app.selected);
    // A selected job may have changed robot or finished: keep brackets, route and pins on the right thing.
    const object = objectFor(app.selected);
    if (object !== selection.selected) selection.select(object, { silent: true });
    const robot = robotOf(app.selected);
    scene.showRoute(robot?.id ?? null);
    if (parseRef(app.selected).kind === 'robot') scene.showPins(robot?.jobId ?? null);
  }
}

// ---------------------------------------------------------------- controls bar, help, keys

$('controls').innerHTML = [
  ['plus', 'Zoom in (+)', 'zoom-in'], ['minus', 'Zoom out (−)', 'zoom-out'], 'sep',
  ['rotateLeft', 'Rotate left (Q)', 'rotate-left'], ['rotateRight', 'Rotate right (R)', 'rotate-right'], 'sep',
  ['home', 'Home view of the site (H)', 'home'], ['quality', 'Low quality: no shadows, fewer trees (L)', 'low'], ['keyboard', 'Keyboard shortcuts (?)', 'help'],
].map((entry) => (entry === 'sep' ? '<span class="sep"></span>' : `<button class="icon-button" data-tool="${entry[2]}" title="${entry[1]}" aria-label="${entry[1]}">${icon(entry[0], 18)}</button>`)).join('');

function setLow(on) {
  quality.setLow(on);
  scene.setLowQuality(on);
  setLowQualityPreference(on);
  $('controls').querySelector('[data-tool="low"]').classList.toggle('on', on);
  fitSun(app.siteId);
}

const help = $('help');
$('help-keys').innerHTML = KEYS.map(([key, text]) => `<dt><kbd>${key}</kbd></dt><dd>${text}</dd>`).join('');
$('help-close').innerHTML = icon('close', 18);
const toggleHelp = (open = help.hidden) => { help.hidden = !open; };
$('help-close').addEventListener('click', () => toggleHelp(false));
help.addEventListener('click', (event) => { if (event.target === help) toggleHelp(false); });

const tools = {
  'zoom-in': () => stage.zoomBy(1.3),
  'zoom-out': () => stage.zoomBy(1 / 1.3),
  'rotate-left': () => stage.rotate(-1),
  'rotate-right': () => stage.rotate(1),
  home: () => flyToSite(app.siteId),
  low: () => setLow(!quality.low),
  help: () => toggleHelp(),
};
$('controls').addEventListener('click', (event) => {
  const button = event.target.closest('[data-tool]');
  if (!button) return;
  tools[button.dataset.tool]();
  if (event.detail > 0) button.blur(); // a mouse click must not leave focus there (Space would press it again)
});

bindKeys({
  '/': () => topbar.focusSearch(),
  '?': () => toggleHelp(),
  ' ': () => actions.togglePause(),
  '.': () => actions.cycleSpeed(),
  '+': tools['zoom-in'],
  '=': tools['zoom-in'],
  '-': tools['zoom-out'],
  h: tools.home,
  f: () => focus(),
  l: tools.low,
  t: () => switchTheme(WORLD_THEMES[(WORLD_THEMES.indexOf(theme.id) + 1) % WORLD_THEMES.length]),
  1: () => setSite('A'),
  2: () => setSite('B'),
  escape: () => {
    if (!help.hidden) toggleHelp(false);
    else {
      topbar.closeMenus();
      select(null, { fly: false });
    }
  },
});

// ---------------------------------------------------------------- style picker: live theme switch

const picker = $('theme-picker');
picker.innerHTML = WORLD_THEMES.map((id) => `<option value="${id}">${worldTheme(id).short}</option>`).join('');
picker.value = theme.id;

/**
 * Switch the theme live: fonts first, then in one task the page tokens, the 3D look and palette and a rebuilt
 * world (materials are picked at build time). The simulation keeps running; camera, site, selection, follow,
 * pause and speed stay.
 */
let switching = false;
async function switchTheme(id) {
  if (switching || id === theme.id || !WORLD_THEMES.includes(id)) return;
  switching = true;
  const next = worldTheme(id);
  await loadFonts(next);
  const { follow: following } = app;
  const old = scene;
  theme = applyPageTheme(next.id, stage);
  stage.scene.fog.color.setHex(PALETTE.background);
  [stage.scene.fog.near, stage.scene.fog.far] = PALETTE.fog;
  scene = buildWorldScene(world, state);
  mountScene(scene, { keepCamera: true });
  scene.sync(state, 0);
  scene.setLowQuality(quality.low);
  stage.setLowQuality(quality.low);
  fitSun(app.siteId);
  old.root.traverse((object) => {
    if (object.isInstancedMesh) object.dispose();
    if (object.material?.map) object.material.map.dispose();
  });
  select(app.selected, { fly: false }); // brackets, route and pins on the rebuilt objects
  app.follow = following;
  writeThemeParam(theme.id);
  picker.value = theme.id;
  switching = false;
}
picker.addEventListener('change', () => {
  switchTheme(picker.value);
  picker.blur(); // Space and keys go back to the world
});

// ---------------------------------------------------------------- frame loop

/** Keep the camera over the world: clamp the orbit target to the yard. */
function clampTarget() {
  const { x0, x1, z0, z1 } = scene.bounds;
  const target = stage.controls.target;
  const x = THREE.MathUtils.clamp(target.x, x0, x1);
  const z = THREE.MathUtils.clamp(target.z, z0, z1);
  if (x !== target.x || z !== target.z) {
    stage.camera.position.x += x - target.x;
    stage.camera.position.z += z - target.z;
    target.x = x;
    target.z = z;
  }
}

/** Follow a selected robot: shift the camera with it until the user drags. */
function follow() {
  const robot = app.follow ? state.robots.find((candidate) => candidate.id === app.follow) : null;
  if (!robot) return;
  const pose = poseAt(world, state, robot); // follow the drawn pose, not the 0.1 s simulation steps
  const dx = pose.x - lastFollow[0];
  const dz = pose.z - lastFollow[1];
  lastFollow = [pose.x, pose.z];
  if (stage.flight) {
    stage.flight.toTarget.x += dx;
    stage.flight.toTarget.z += dz;
  } else {
    stage.camera.position.x += dx;
    stage.camera.position.z += dz;
    stage.controls.target.x += dx;
    stage.controls.target.z += dz;
  }
}

stage.onFrame((seconds) => {
  if (!app.paused) advance(world, state, seconds * app.speed);
  scene.sync(state, seconds);
  follow();
  clampTarget();
  sinceRender += seconds;
  renderPanels();
});

// ---------------------------------------------------------------- start

fitSun(app.siteId);
setLow(quality.low);
if (app.siteId !== 'A') {
  const { center, radius } = scene.sites.get(app.siteId);
  stage.flyTo(center, { radius, seconds: 0.01 });
}
if (fromUrl.sel) select(fromUrl.sel);
renderPanels(true);
$('loader-mark').innerHTML = icon('logo', 40);
requestAnimationFrame(() => $('loader').classList.add('done'));
// Test hook for browser checks: read-only access to the live state and a few actions.
window.fleetFloor = { state, world, app, select, setSite, stage, switchTheme, get theme() { return theme.id; }, get scene() { return scene; } };
