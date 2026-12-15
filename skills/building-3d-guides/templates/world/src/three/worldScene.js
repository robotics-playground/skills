// The 3D world is a view of the simulation state: built once from the model, then `sync(state)` every frame.
// No business logic here: positions, counts and colours all come from `state`.
import * as THREE from 'three';
import { cachedGeometry } from '@core/geometry.js';
import { instanced, setDensity } from '@core/instancing.js';
import { material } from '@core/materials.js';
import { buildAmr } from './parts/amr.js';
import { buildSite, siteRect } from './parts/building.js';
import { buildCharger, buildConveyor, buildRack, buildStaging, buildStation } from './parts/facilities.js';
import { buildCart, buildTugger } from './parts/tugger.js';
import { buildYard } from './parts/yard.js';
import { MODE_LIGHT, PALETTE } from './palette.js';
import { poseAt } from '../sim/fleetSim.js';

const CONVEYOR_SPEED = 1; // m/s, matches the 26 s a carton stays on the belt in the simulation
const LOW_DENSITY = 0.35;

/** Glowing status ring on the floor under a robot (palettes with `halo`); colour follows the robot mode. */
function statusHalo(radius) {
  const halo = new THREE.Mesh(
    cachedGeometry(`halo:${radius}`, () => new THREE.RingGeometry(radius * 0.78, radius, 48).rotateX(-Math.PI / 2)),
    new THREE.MeshBasicMaterial({ color: PALETTE.grey, transparent: true, opacity: 0.55, blending: THREE.AdditiveBlending, depthWrite: false, toneMapped: false }),
  );
  halo.name = 'Status halo';
  halo.position.y = 0.012;
  halo.renderOrder = 1;
  halo.raycast = () => {};
  return halo;
}

function zoneCenter(zone, cell) {
  return [(zone.at[0] + (zone.size[0] - 1) / 2) * cell, (zone.at[1] + (zone.size[1] - 1) / 2) * cell];
}

function mapPin() {
  const group = new THREE.Group();
  group.name = 'Map pin';
  const geometry = cachedGeometry('pin', () => {
    const points = [[0, 0], [0.12, 0.35], [0.3, 0.75], [0.34, 0.95], [0.3, 1.12], [0.18, 1.25], [0, 1.3]].map(([r, y]) => new THREE.Vector2(r, y));
    return new THREE.LatheGeometry(points, 24);
  });
  const pin = new THREE.Mesh(geometry, material(PALETTE.accent, { kind: 'plastic' }));
  pin.castShadow = true;
  const dot = new THREE.Mesh(cachedGeometry('pin-dot', () => new THREE.SphereGeometry(0.13, 16, 10)), new THREE.MeshBasicMaterial({ color: 0xffffff }));
  dot.position.y = 0.98;
  dot.scale.z = 0.5;
  group.add(pin, dot);
  group.traverse((child) => { child.raycast = () => {}; });
  group.visible = false;
  return group;
}

/**
 * Build the world. Returns the Stage content plus:
 *  objects: Map(ref -> Object3D) for selection ('robot:A-01', 'zone:A-R1', 'site:A');
 *  sites: Map(id -> { center: Vector3, radius }); bounds; sync(state, seconds); setLowQuality(on);
 *  showRoute(robotId | null); showPins(job | null).
 */
export function buildWorldScene(world, state) {
  const cell = world.CELL;
  const root = new THREE.Group();
  root.name = 'Fleet Floor world';
  const objects = new Map();
  const decor = [];
  const sites = new Map();
  const rects = [];

  for (const site of world.SITES) {
    const built = buildSite(world, site);
    root.add(built.group);
    objects.set(`site:${site.id}`, built.slab);
    rects.push(built.rect);
    const { x0, x1, z0, z1 } = built.rect;
    sites.set(site.id, { center: new THREE.Vector3((x0 + x1) / 2, 0, (z0 + z1) / 2 + 0.5), radius: Math.max(x1 - x0, z1 - z0) * 0.52, rect: built.rect });
  }
  const roadCols = world.model.MAP[world.model.MAP.findIndex((row) => row.includes('='))];
  const roadRow = world.model.MAP.findIndex((row) => row.includes('='));
  const roadRect = {
    x0: (roadCols.indexOf('=') - 0.5) * cell, x1: (roadCols.lastIndexOf('=') + 0.5) * cell,
    z0: (roadRow - 0.5) * cell, z1: (roadRow + 1.5) * cell,
  };
  const yard = buildYard(world, rects, roadRect);
  root.add(yard.group);
  decor.push(...yard.decor);

  // Zones.
  const zoneViews = new Map();
  let stationNumber = 0;
  for (const zone of world.ZONES) {
    if (zone.kind === 'home') continue;
    const group = new THREE.Group();
    group.name = zone.name;
    group.userData.entityId = `zone:${zone.id}`;
    group.userData.label = zone.name;
    const [x, z] = zoneCenter(zone, cell);
    group.position.set(x, 0, z);
    let built;
    if (zone.kind === 'rack') built = buildRack(zone, cell);
    else if (zone.kind === 'station') built = buildStation(zone, cell, `P${(stationNumber += 1)}`);
    else if (zone.kind === 'staging') built = buildStaging(zone, cell);
    else if (zone.kind === 'charger') {
      built = buildCharger(zone, zone.serves === 'tugger' ? 'TUG' : zone.id.slice(-2), { tugger: zone.serves === 'tugger' });
      const dx = zone.at[0] - zone.access[0];
      const dz = zone.at[1] - zone.access[1];
      group.rotation.y = -Math.atan2(dz, dx);
    } else if (zone.kind === 'conveyor') {
      const length = zone.size[0] * cell;
      built = buildConveyor(length);
      group.position.set((zone.at[0] - 0.5) * cell, 0, zone.at[1] * cell);
    }
    group.add(built.group);
    root.add(group);
    objects.set(`zone:${zone.id}`, group);
    zoneViews.set(zone.id, { zone, group, ...built });
  }
  const conveyor = [...zoneViews.values()].find((view) => view.zone.kind === 'conveyor');

  // Robots.
  const robotViews = new Map();
  for (const robot of state.robots) {
    const built = robot.kind === 'tugger' ? buildTugger(robot.id) : buildAmr(robot.id);
    const { group } = built;
    group.userData.entityId = `robot:${robot.id}`;
    group.userData.label = robot.id;
    root.add(group);
    objects.set(`robot:${robot.id}`, group);
    const view = { ...built, mode: null };
    if (PALETTE.halo) {
      view.halo = statusHalo(robot.kind === 'tugger' ? 1.05 : 0.72);
      group.add(view.halo);
    }
    if (robot.kind === 'tugger') {
      view.carts = [0, 1, 2].map((index) => buildCart(index));
      for (const cart of view.carts) root.add(cart.group);
      const back = [-Math.cos(robot.heading), -Math.sin(robot.heading)];
      view.trail = [[robot.x + back[0] * 0.8, robot.z + back[1] * 0.8], [robot.x + back[0] * 12, robot.z + back[1] * 12]];
    }
    robotViews.set(robot.id, view);
  }

  // Selection helpers: two map pins (pick, drop) and route dots for the selected robot.
  const pins = [mapPin(), mapPin()];
  root.add(...pins);
  const maxDots = 90;
  const dots = instanced(cachedGeometry('route-dot', () => new THREE.CircleGeometry(0.09, 12).rotateX(-Math.PI / 2)), new THREE.MeshBasicMaterial({ color: PALETTE.accent }),
    Array.from({ length: maxDots }, () => ({ position: [0, -5, 0] })), { shadows: false });
  dots.name = 'Route dots';
  dots.count = 0;
  root.add(dots);
  let routeRobot = null;
  let pinJob = null;
  let elapsed = 0;

  const bounds = yard.bounds;
  const matrix = new THREE.Matrix4();

  function syncRobot(current, robot, view, seconds) {
    const { group } = view;
    const pose = poseAt(world, current, robot); // smooth between fixed simulation steps
    group.position.set(pose.x, 0, pose.z);
    group.rotation.y = -pose.heading;
    if (view.mode !== robot.mode) {
      view.mode = robot.mode;
      view.ringMaterial.color.setHex(MODE_LIGHT[robot.mode]);
      view.halo?.material.color.setHex(MODE_LIGHT[robot.mode]);
    }
    view.lidarHead.rotation.y += seconds * (robot.v > 0 ? 14 : 4);
    if (view.wheels) for (const wheel of view.wheels) wheel.rotation.y += (robot.v * seconds) / 0.075;
    if (view.deck) {
      view.deck.position.y = 0.315 + pose.lift * 0.1;
      view.tote.visible = robot.carrying > 0 || (robot.mode === 'picking' && robot.lift > 0.6);
    }
    if (view.carts) syncCarts(robot, pose, view);
    if (view.beaconMaterial) view.beaconMaterial.color.setHex(robot.v > 0 && Math.floor(elapsed * 3) % 2 === 0 ? PALETTE.amber : 0x7a5a1a);
  }

  // Carts follow the path the tugger's hitch has driven (visual only).
  function syncCarts(robot, pose, view) {
    const hitch = [pose.x - Math.cos(pose.heading) * 0.8, pose.z - Math.sin(pose.heading) * 0.8];
    const trail = view.trail;
    if (Math.hypot(hitch[0] - trail[0][0], hitch[1] - trail[0][1]) > 0.05) trail.unshift(hitch);
    else trail[0] = hitch;
    if (trail.length > 400) trail.length = 400;
    const pointAt = (distance) => {
      let left = distance;
      for (let i = 0; i < trail.length - 1; i += 1) {
        const [ax, az] = trail[i];
        const [bx, bz] = trail[i + 1];
        const length = Math.hypot(bx - ax, bz - az);
        if (left <= length) return [ax + ((bx - ax) * left) / length, az + ((bz - az) * left) / length];
        left -= length;
      }
      return trail[trail.length - 1];
    };
    view.carts.forEach((cart, index) => {
      const front = pointAt(0.15 + index * 1.55);
      const back = pointAt(1.25 + index * 1.55);
      const angle = Math.atan2(front[1] - back[1], front[0] - back[0]);
      cart.group.position.set((front[0] + back[0]) / 2, 0, (front[1] + back[1]) / 2);
      cart.group.rotation.y = -angle;
      cart.setTotes(Math.max(0, Math.min(2, robot.carrying - index * 2)));
    });
  }

  function syncZones(state) {
    const busyCells = new Set(state.robots.filter((robot) => robot.mode === 'dropping' || robot.mode === 'picking').map((robot) => robot.held[0]));
    for (const view of zoneViews.values()) {
      const { zone } = view;
      const z = state.zones[zone.id];
      if (zone.kind === 'rack' || zone.kind === 'staging') view.update(z.totes);
      else if (zone.kind === 'station') view.update(z.totes, busyCells.has(world.key(zone.access)));
      else if (zone.kind === 'charger') {
        const robot = z.robotId ? state.robots.find((candidate) => candidate.id === z.robotId) : null;
        view.update(robot?.mode === 'charging' ? 'Charging' : robot ? 'Reserved' : 'Free');
      }
    }
    if (conveyor) {
      const start = conveyor.group.position.x;
      conveyor.update(state.conveyor.map((item) => zoneCenter(world.zones.get(item.station), cell)[0] - start + (state.t - item.born) * CONVEYOR_SPEED));
    }
  }

  function syncRoute(state) {
    const robot = routeRobot ? state.robots.find((candidate) => candidate.id === routeRobot) : null;
    if (!robot || robot.route.length === 0) {
      dots.count = 0;
      return;
    }
    let count = 0;
    const start = poseAt(world, state, robot);
    let previous = [start.x, start.z];
    for (const cellKey of robot.route) {
      const next = world.center(cellKey);
      for (const f of [0.33, 0.66, 1]) {
        if (count >= maxDots) break;
        dots.setMatrixAt(count, matrix.makeTranslation(previous[0] + (next[0] - previous[0]) * f, 0.03, previous[1] + (next[1] - previous[1]) * f));
        count += 1;
      }
      previous = next;
    }
    dots.count = count;
    dots.instanceMatrix.needsUpdate = true;
    dots.boundingSphere = null;
  }

  function syncPins(state) {
    const job = pinJob === null ? null : state.jobs.find((candidate) => candidate.id === pinJob);
    const done = !job || job.status === 'done';
    [job?.from, job?.to].forEach((zoneId, index) => {
      const pin = pins[index];
      const show = !done && zoneId && !(index === 0 && job.pickedAt !== null);
      pin.visible = Boolean(show);
      if (!show) return;
      const zone = world.zones.get(zoneId);
      const [x, z] = zoneCenter(zone, cell);
      const height = zone.kind === 'rack' ? 2.5 : 2;
      pin.position.set(x, height + Math.sin(elapsed * 2.4 + index) * 0.12, z);
      pin.rotation.y = elapsed * 0.8;
    });
  }

  return {
    root,
    // Home view: Assembly Hall A, three-quarter view from the open (south-east) side.
    view: { target: sites.get('A').center.toArray(), radius: sites.get('A').radius, polar: 54, azimuth: 24 },
    objects,
    sites,
    bounds,
    sync(current, seconds) {
      elapsed += seconds;
      for (const robot of current.robots) syncRobot(current, robot, robotViews.get(robot.id), seconds);
      syncZones(current);
      syncRoute(current);
      syncPins(current);
    },
    showRoute(robotId) { routeRobot = robotId; },
    showPins(jobId) { pinJob = jobId; },
    setLowQuality(on) {
      for (const mesh of decor) setDensity(mesh, on ? LOW_DENSITY : 1);
    },
  };
}

export { siteRect };
