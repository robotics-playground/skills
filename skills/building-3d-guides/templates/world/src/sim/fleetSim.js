// The one simulation loop of the world. Plain data in, plain data out: no three.js, no DOM, no clock,
// no Math.random. Everything the scene and the panels show comes from `state`.
//
//   const world = createWorld();            // static: graph + zone table, built once from src/data/model.js
//   const state = createState(world, 7);    // seeded state (JSON-safe)
//   advance(world, state, seconds);         // runs fixed steps of RULES.step; same seed + same steps = same state
//
// Rules: robots get jobs (rack -> station, bay -> rack, rack -> bay, bay -> bay for the tugger), plan a path
// with A* on the one-way lane graph, reserve cells ahead (no two robots ever hold the same cell), accelerate,
// brake and turn in place, pick and drop totes, and charge when the battery is low.
import { drawRandom, seedFrom } from '@core/seededRandom.js';
import * as MODEL from '../data/model.js';
import { buildGraph, cellOf, findPath, keyOf } from './grid.js';

const WORKING = new Set(['toPick', 'picking', 'toDrop', 'dropping']);

/**
 * @typedef {object} RobotState
 * @property {string} id
 * @property {string} site
 * @property {'amr' | 'tugger'} kind
 * @property {number} x      metres (world)
 * @property {number} z
 * @property {number} heading radians; forward = (cos, sin) in x / z
 * @property {number} v      m/s
 * @property {number[]} held  reserved cells, held[0] = the cell the robot is in
 * @property {number[]} route cells still to drive (route[0] = next cell)
 * @property {number | null} goal
 * @property {'parked' | 'toHome' | 'toPick' | 'picking' | 'toDrop' | 'dropping' | 'toCharger' | 'charging'} mode
 * @property {number | null} jobId
 * @property {string | null} chargerId
 * @property {number} battery percent
 * @property {number} dwell  seconds left of the current pick / drop
 * @property {number} waited seconds blocked
 * @property {number} odometer metres
 * @property {number} carrying totes on board
 * @property {boolean} needsCharge
 * @property {number} lift   0..1 lift deck height
 *
 * @typedef {object} Job
 * @property {number} id
 * @property {'tote' | 'putaway' | 'outbound' | 'kit'} kind
 * @property {string} site
 * @property {string} from  zone id
 * @property {string} to    zone id
 * @property {number} qty
 * @property {string | null} robotId
 * @property {'queued' | 'toPick' | 'picking' | 'toDrop' | 'dropping' | 'done'} status
 * @property {number} createdAt
 * @property {number | null} assignedAt
 * @property {number | null} pickedAt
 * @property {number | null} doneAt
 */

/** Static part of the world: graph, zone table, cells. Built once from the model. */
export function createWorld(model = MODEL) {
  const { MAP, ZONES, ROBOTS, SITES, RULES, CELL } = model;
  const width = Math.max(...MAP.map((row) => row.length));
  const key = ([col, row]) => keyOf(col, row, width);
  const spurLinks = ZONES.filter((zone) => zone.kind === 'charger' || zone.kind === 'home').map((zone) => [zone.at, zone.access]);
  const graph = buildGraph(MAP, spurLinks);
  const zones = new Map(ZONES.map((zone) => [zone.id, zone]));
  return {
    model, graph, zones, CELL, RULES, SITES, ROBOTS, ZONES,
    key,
    /** Cell a robot of `kind` stops at to work at a zone. */
    accessKey(zone, kind = 'amr') {
      if (kind === 'tugger' && zone.roadAccess) return key(zone.roadAccess);
      if (zone.kind === 'charger' || zone.kind === 'home') return key(zone.at);
      return key(zone.access);
    },
    /** World centre [x, z] of a cell key. */
    center(cell) {
      const [col, row] = cellOf(cell, graph);
      return [col * CELL, row * CELL];
    },
  };
}

/** Fresh state from a seed (number or text). */
export function createState(world, seed = 1) {
  const state = {
    seed: seedFrom(seed), rng: seedFrom(seed), t: 0, tick: 0, acc: 0,
    nextJob: 1, nextEvent: 1, receiveTimer: 0,
    robots: [], zones: {}, jobs: [], reservations: {}, events: [], conveyor: [],
    totals: { done: 0, onTime: 0, boxes: 0, delivered: 0 },
  };
  for (const zone of world.ZONES) {
    state.zones[zone.id] = { totes: zone.totes ?? 0, reserved: 0, inbound: 0, progress: 0, processed: 0, starved: false, robotId: null, sessions: 0, energyKwh: 0, sessionStart: null };
  }
  for (const spec of world.ROBOTS) {
    const home = world.zones.get(spec.home);
    const cell = world.key(home.at);
    const [x, z] = world.center(cell);
    const [ac, ar] = home.access;
    const heading = Math.atan2(ar - home.at[1], ac - home.at[0]); // face the lane
    const robot = {
      id: spec.id, site: spec.site, kind: spec.kind, x, z, heading, v: 0,
      held: [cell], route: [], goal: null, mode: 'parked', jobId: null, chargerId: null,
      battery: Math.round(45 + drawRandom(state) * 50), dwell: 0, waited: 0, odometer: 0, carrying: 0,
      needsCharge: false, lift: 0, blockedBy: null,
    };
    state.reservations[cell] = robot.id;
    if (home.kind === 'charger') state.zones[home.id].robotId = robot.id;
    state.robots.push(robot);
  }
  return state;
}

/** Run as many fixed steps as `seconds` holds (remainder kept in state.acc). Returns the number of steps. */
export function advance(world, state, seconds, maxSteps = 200) {
  const dt = world.RULES.step;
  state.acc += seconds;
  let steps = 0;
  while (state.acc >= dt - 1e-9 && steps < maxSteps) {
    step(world, state);
    state.acc -= dt;
    steps += 1;
  }
  if (steps === maxSteps) state.acc = 0; // a long pause (hidden tab) does not replay minutes at once
  return steps;
}

/**
 * Pose to draw a robot this frame. The simulation moves in fixed steps of RULES.step; the screen draws far more
 * often. Blend from the pose before the last step to the current one by the part of a step already waiting in
 * state.acc, so motion is smooth. Draw-only: the simulation never reads it.
 * @returns {{x: number, z: number, heading: number, lift: number}}
 */
export function poseAt(world, state, robot) {
  if (robot.px === undefined) return { x: robot.x, z: robot.z, heading: robot.heading, lift: robot.lift };
  const a = Math.min(1, Math.max(0, state.acc / world.RULES.step));
  let turn = robot.heading - robot.ph;
  turn = Math.atan2(Math.sin(turn), Math.cos(turn)); // the short way round
  return {
    x: robot.px + (robot.x - robot.px) * a,
    z: robot.pz + (robot.z - robot.pz) * a,
    heading: robot.ph + turn * a,
    lift: robot.pl + (robot.lift - robot.pl) * a,
  };
}

/** One fixed step of RULES.step seconds. Mutates and returns `state`. */
export function step(world, state) {
  const dt = world.RULES.step;
  state.t = +(state.t + dt).toFixed(6);
  state.tick += 1;
  // Pose before this step, so the screen can draw robots between two steps (see poseAt).
  for (const robot of state.robots) {
    robot.px = robot.x;
    robot.pz = robot.z;
    robot.ph = robot.heading;
    robot.pl = robot.lift;
  }
  createJobs(world, state);
  runStations(world, state, dt);
  receive(world, state, dt);
  assignJobs(world, state);
  manageCharging(world, state);
  for (const robot of state.robots) updateRobot(world, state, robot, dt);
  releaseChargers(world, state);
  prune(world, state);
  return state;
}

// ---------------------------------------------------------------- events

function log(state, level, text, ref = null) {
  state.events.push({ id: state.nextEvent++, t: state.t, level, text, ref });
  if (state.events.length > 60) state.events.shift();
}

// ---------------------------------------------------------------- jobs

const active = (job) => job.status !== 'done';
const available = (state, zone) => state.zones[zone.id].totes - state.zones[zone.id].reserved;
const space = (state, zone) => zone.capacity - state.zones[zone.id].totes - state.zones[zone.id].inbound;

function zonesOf(world, site, kind) {
  return world.ZONES.filter((zone) => zone.site === site && zone.kind === kind);
}

function addJob(world, state, kind, site, from, to, qty) {
  const job = {
    id: state.nextJob++, kind, site, from: from.id, to: to.id, qty, robotId: null, status: 'queued',
    createdAt: state.t, assignedAt: null, pickedAt: null, doneAt: null,
  };
  state.zones[from.id].reserved += qty;
  state.zones[to.id].inbound += qty;
  state.jobs.push(job);
  return job;
}

// Highest by `score`, ties broken by zone id order (deterministic).
function best(list, score) {
  let found = null;
  let top = -Infinity;
  for (const item of list) {
    const value = score(item);
    if (value > top) {
      top = value;
      found = item;
    }
  }
  return found;
}

function createJobs(world, state) {
  const { RULES } = world;
  const count = (kind) => state.jobs.filter((job) => job.kind === kind && active(job)).length;

  // Site A: each pick station pulls totes from the rack with the most stock.
  for (const station of zonesOf(world, 'A', 'station')) {
    const s = state.zones[station.id];
    while (s.totes + s.inbound < RULES.stationBuffer) {
      const source = best(zonesOf(world, 'A', 'rack').filter((zone) => available(state, zone) > 0), (zone) => available(state, zone));
      if (!source) break;
      addJob(world, state, 'tote', 'A', source, station, 1);
    }
  }
  // Site A: put away totes from the inbound bay into the emptiest rack.
  const inboundA = world.zones.get('A-S1');
  while (count('putaway') < RULES.maxPutaway && available(state, inboundA) > 0) {
    const target = best(zonesOf(world, 'A', 'rack').filter((zone) => space(state, zone) > 0), (zone) => -(state.zones[zone.id].totes + state.zones[zone.id].inbound) / zone.capacity);
    if (!target) break;
    addJob(world, state, 'putaway', 'A', inboundA, target, 1);
  }
  // Site B: keep the outbound bay topped up for the tugger.
  const outboundB = world.zones.get('B-S1');
  const sb = state.zones[outboundB.id];
  while (sb.totes + sb.inbound < RULES.stagingTarget && count('outbound') < 3) {
    const source = best(zonesOf(world, 'B', 'rack').filter((zone) => available(state, zone) > 0), (zone) => available(state, zone));
    if (!source) break;
    addJob(world, state, 'outbound', 'B', source, outboundB, 1);
  }
  // Yard: one tugger run when a full kit waits in bay B and bay A has room.
  const tugger = state.robots.find((robot) => robot.kind === 'tugger');
  if (tugger && count('kit') === 0 && available(state, outboundB) >= RULES.kitTotes && space(state, inboundA) >= RULES.kitTotes
    && tugger.battery >= RULES.battery.low + 10) {
    addJob(world, state, 'kit', 'B', outboundB, inboundA, RULES.kitTotes);
  }
}

function runStations(world, state, dt) {
  for (const station of world.ZONES) {
    if (station.kind !== 'station') continue;
    const s = state.zones[station.id];
    if (s.totes > 0) {
      s.starved = false;
      s.progress += dt / world.RULES.stationCycle;
      if (s.progress >= 1) {
        s.progress = 0;
        s.totes -= 1;
        s.processed += 1;
        state.totals.boxes += 1;
        state.conveyor.push({ id: state.totals.boxes, born: state.t, station: station.id });
      }
    } else if (s.inbound === 0 && !s.starved) {
      s.starved = true;
      log(state, 'warn', `${station.name} is waiting for totes`, `zone:${station.id}`);
    }
  }
}

// A supplier tote arrives in a random site B rack with room (seeded).
function receive(world, state, dt) {
  state.receiveTimer += dt;
  if (state.receiveTimer < world.RULES.receiveEvery) return;
  state.receiveTimer = 0;
  const racks = zonesOf(world, 'B', 'rack').filter((zone) => space(state, zone) > 0);
  if (!racks.length) return;
  const rack = racks[Math.floor(drawRandom(state) * racks.length)];
  state.zones[rack.id].totes += 1;
}

function free(robot, rules) {
  if (robot.jobId !== null || robot.needsCharge) return false;
  if (robot.mode === 'parked' || robot.mode === 'toHome') return robot.battery >= rules.battery.low;
  return robot.mode === 'charging' && robot.battery >= 80;
}

function assignJobs(world, state) {
  for (const job of state.jobs) {
    if (job.status !== 'queued') continue;
    const kind = job.kind === 'kit' ? 'tugger' : 'amr';
    const from = world.zones.get(job.from);
    const goal = world.accessKey(from, kind);
    const [gc, gr] = cellOf(goal, world.graph);
    const candidates = state.robots.filter((robot) => robot.kind === kind && robot.site === job.site && free(robot, world.RULES));
    const robot = best(candidates, (candidate) => {
      const [c, r] = cellOf(candidate.held[0], world.graph);
      return -(Math.abs(c - gc) + Math.abs(r - gr));
    });
    if (!robot) continue;
    if (robot.mode === 'charging') endCharge(world, state, robot);
    job.robotId = robot.id;
    job.status = 'toPick';
    job.assignedAt = state.t;
    robot.jobId = job.id;
    robot.mode = 'toPick';
    setGoal(world, state, robot, goal);
  }
}

// ---------------------------------------------------------------- charging

function chargerFor(world, state, robot) {
  const options = world.ZONES.filter((zone) => zone.kind === 'charger' && zone.site === robot.site && zone.serves === robot.kind && state.zones[zone.id].robotId === null);
  const [rc, rr] = cellOf(robot.held[0], world.graph);
  return best(options, (zone) => -(Math.abs(zone.at[0] - rc) + Math.abs(zone.at[1] - rr)));
}

function sendToCharger(world, state, robot) {
  const charger = chargerFor(world, state, robot);
  if (!charger) return false;
  state.zones[charger.id].robotId = robot.id;
  robot.chargerId = charger.id;
  robot.mode = 'toCharger';
  setGoal(world, state, robot, world.key(charger.at));
  return true;
}

function manageCharging(world, state) {
  const { battery } = world.RULES;
  for (const robot of state.robots) {
    if (robot.jobId !== null || robot.mode === 'toCharger' || robot.mode === 'charging') continue;
    const home = world.zones.get(world.ROBOTS.find((spec) => spec.id === robot.id).home);
    // The tugger parks on its charger: it charges whenever it is home.
    if (home.kind === 'charger' && robot.mode === 'parked' && robot.battery < battery.full - 5) {
      startCharge(world, state, robot, home);
      continue;
    }
    if (robot.needsCharge || (robot.mode === 'parked' && robot.battery < battery.opportunity)) {
      if (home.kind === 'charger') {
        if (robot.mode !== 'toHome' && robot.mode !== 'parked') goHome(world, state, robot);
      } else if (!sendToCharger(world, state, robot) && robot.mode !== 'toHome' && robot.mode !== 'parked') {
        goHome(world, state, robot); // wait at home until a charger is free
      }
    }
  }
}

function startCharge(world, state, robot, charger) {
  const z = state.zones[charger.id];
  z.robotId = robot.id;
  z.sessions += 1;
  z.sessionStart = state.t;
  robot.chargerId = charger.id;
  robot.mode = 'charging';
  robot.needsCharge = false;
}

function endCharge(world, state, robot) {
  if (robot.chargerId) state.zones[robot.chargerId].sessionStart = null;
  robot.mode = 'parked';
}

// A charger is free again once its robot has driven out of the spur.
function releaseChargers(world, state) {
  for (const zone of world.ZONES) {
    if (zone.kind !== 'charger') continue;
    const z = state.zones[zone.id];
    if (z.robotId === null) continue;
    const robot = state.robots.find((candidate) => candidate.id === z.robotId);
    const cell = world.key(zone.at);
    if (robot.chargerId === zone.id && (robot.mode === 'toCharger' || robot.mode === 'charging')) continue;
    if (robot.held.includes(cell)) continue;
    z.robotId = null;
    if (robot.chargerId === zone.id) robot.chargerId = null;
  }
}

function goHome(world, state, robot) {
  const spec = world.ROBOTS.find((candidate) => candidate.id === robot.id);
  robot.mode = 'toHome';
  setGoal(world, state, robot, world.key(world.zones.get(spec.home).at));
}

// ---------------------------------------------------------------- driving

/** Plan from the last reserved cell, so a robot never drops a reservation it is driving into. */
function setGoal(world, state, robot, goal, avoid = null) {
  robot.goal = goal;
  const from = robot.held[robot.held.length - 1];
  const path = findPath(world.graph, from, goal, { avoid });
  if (path === null) throw new Error(`${robot.id}: no path from ${from} to ${goal}`);
  robot.route = [...robot.held.slice(1), ...path];
  robot.waited = 0;
}

const angleTo = (from, to) => Math.atan2(Math.sin(to - from), Math.cos(to - from));

function updateRobot(world, state, robot, dt) {
  const { battery } = world.RULES;
  robot.lift += ((robot.carrying > 0 || robot.mode === 'picking' ? 1 : 0) - robot.lift) * Math.min(1, dt * 3);

  if (robot.mode === 'charging') {
    const charger = world.zones.get(robot.chargerId);
    const gain = Math.min(charger.rate * dt, 100 - robot.battery);
    robot.battery += gain;
    const spec = world.ROBOTS.find((candidate) => candidate.id === robot.id);
    state.zones[charger.id].energyKwh += (gain / 100) * spec.batteryKwh;
    if (robot.battery >= battery.full) {
      log(state, 'info', `${robot.id} charged to ${Math.round(robot.battery)} % at ${charger.name}`, `robot:${robot.id}`);
      endCharge(world, state, robot);
      if (charger.kind === 'charger' && charger.id !== spec.home) goHome(world, state, robot);
    }
    return;
  }

  if (robot.dwell > 0) {
    robot.dwell -= dt;
    robot.battery = Math.max(0, robot.battery - battery.workPerSecond * dt);
    if (robot.dwell <= 1e-9) finishDwell(world, state, robot);
    return;
  }

  const moved = drive(world, state, robot, dt);
  robot.odometer += moved;
  robot.battery = Math.max(0, robot.battery - moved * battery.perMetre[robot.kind] - (moved === 0 ? battery.idlePerSecond * dt : 0));

  if (robot.route.length === 0 && robot.held.length === 1 && robot.v === 0 && robot.goal === robot.held[0]) arrive(world, state, robot);
}

function drive(world, state, robot, dt) {
  const limits = world.RULES[robot.kind];
  if (robot.route.length === 0) {
    robot.v = 0;
    return 0;
  }
  // Reserve cells ahead while they are free.
  while (robot.held.length - 1 < world.RULES.lookahead && robot.held.length - 1 < robot.route.length) {
    const next = robot.route[robot.held.length - 1];
    // The route comes back through a cell it still holds (leaving a spur): wait until that cell is behind it.
    if (robot.held.includes(next)) break;
    const owner = state.reservations[next];
    if (owner !== undefined && owner !== robot.id) {
      robot.blockedBy = owner;
      break;
    }
    state.reservations[next] = robot.id;
    robot.held.push(next);
  }
  const [cx, cz] = world.center(robot.held[0]);
  const atCenter = Math.hypot(robot.x - cx, robot.z - cz) < 1e-6;

  // Turn in place at a cell centre (differential drive), also while waiting for the next cell.
  const facing = robot.held.length > 1 ? robot.held[1] : robot.route[0];
  if (atCenter) {
    const [fx, fz] = world.center(facing);
    const want = Math.atan2(fz - cz, fx - cx);
    const turn = angleTo(robot.heading, want);
    if (Math.abs(turn) > 1e-3) {
      robot.v = 0;
      const stepAngle = Math.sign(turn) * Math.min(Math.abs(turn), limits.turnRate * dt);
      robot.heading = Math.atan2(Math.sin(robot.heading + stepAngle), Math.cos(robot.heading + stepAngle));
      if (robot.held.length === 1) robot.waited += dt;
      return 0;
    }
    robot.heading = want;
  }

  if (robot.held.length === 1) {
    robot.v = 0;
    robot.waited += dt;
    if (robot.waited > world.RULES.replanAfter) replan(world, state, robot);
    return 0;
  }
  robot.waited = 0;
  robot.blockedBy = null;

  // Distance to the next stop: the end of the reserved cells or the next corner.
  const points = robot.held.map((cell) => world.center(cell));
  let stop = Math.hypot(points[1][0] - robot.x, points[1][1] - robot.z);
  for (let i = 1; i < points.length - 1; i += 1) {
    const ax = points[i][0] - points[i - 1][0];
    const az = points[i][1] - points[i - 1][1];
    const bx = points[i + 1][0] - points[i][0];
    const bz = points[i + 1][1] - points[i][1];
    if (Math.abs(ax * bz - az * bx) > 1e-9 || ax * bx + az * bz < 0) break;
    stop += Math.hypot(bx, bz);
  }
  robot.v = Math.min(robot.v + limits.accel * dt, limits.maxSpeed, Math.sqrt(2 * limits.accel * stop));
  let travel = Math.min(robot.v * dt, stop);
  if (stop < 1e-4) travel = stop;
  let moved = 0;
  while (travel > 1e-12 && robot.held.length > 1) {
    const [nx, nz] = world.center(robot.held[1]);
    const dx = nx - robot.x;
    const dz = nz - robot.z;
    const distance = Math.hypot(dx, dz);
    if (travel >= distance - 1e-9) {
      robot.x = nx;
      robot.z = nz;
      travel -= distance;
      moved += distance;
      const left = robot.held.shift();
      if (state.reservations[left] === robot.id && !robot.held.includes(left)) delete state.reservations[left];
      robot.route.shift();
      // Stop at a corner: the turn happens in place on the next steps.
      if (robot.held.length > 1) {
        const [ax, az] = world.center(robot.held[1]);
        if (Math.abs(angleTo(robot.heading, Math.atan2(az - nz, ax - nx))) > 1e-3) break;
      }
    } else {
      robot.x += (dx / distance) * travel;
      robot.z += (dz / distance) * travel;
      moved += travel;
      travel = 0;
    }
  }
  if (robot.held.length === 1 || stop - moved < 1e-6) robot.v = Math.min(robot.v, Math.sqrt(2 * limits.accel * Math.max(0, stop - moved)));
  if (robot.route.length === 0) robot.v = 0;
  return moved;
}

// Blocked too long: look for a way around the blocked cell (only where the lanes give a choice).
function replan(world, state, robot) {
  robot.waited = 0;
  const blocked = robot.route[0];
  if (blocked === robot.goal || (world.graph.out.get(robot.held[0]) ?? []).length < 2) return;
  const before = robot.route.join(',');
  setGoal(world, state, robot, robot.goal, new Set([blocked]));
  if (robot.route.join(',') !== before) {
    const [col, row] = cellOf(blocked, world.graph);
    log(state, 'warn', `${robot.id} blocked by ${robot.blockedBy ?? 'traffic'} at lane ${col}/${row}, rerouting`, `robot:${robot.id}`);
  }
}

function arrive(world, state, robot) {
  const job = robot.jobId === null ? null : state.jobs.find((candidate) => candidate.id === robot.jobId);
  const { RULES } = world;
  if (robot.mode === 'toPick' && job) {
    robot.mode = 'picking';
    job.status = 'picking';
    robot.dwell = robot.kind === 'tugger' ? job.qty * 1.2 : RULES.pickSeconds;
  } else if (robot.mode === 'toDrop' && job) {
    robot.mode = 'dropping';
    job.status = 'dropping';
    robot.dwell = robot.kind === 'tugger' ? job.qty * 1.2 : RULES.dropSeconds;
  } else if (robot.mode === 'toCharger') {
    startCharge(world, state, robot, world.zones.get(robot.chargerId));
  } else if (robot.mode === 'toHome') {
    robot.mode = 'parked';
    robot.goal = null;
  }
}

function finishDwell(world, state, robot) {
  robot.dwell = 0;
  const job = state.jobs.find((candidate) => candidate.id === robot.jobId);
  if (robot.mode === 'picking') {
    const from = state.zones[job.from];
    from.totes -= job.qty;
    from.reserved -= job.qty;
    robot.carrying = job.qty;
    job.pickedAt = state.t;
    job.status = 'toDrop';
    robot.mode = 'toDrop';
    setGoal(world, state, robot, world.accessKey(world.zones.get(job.to), robot.kind));
    return;
  }
  // Dropped: the job is done.
  const to = state.zones[job.to];
  to.totes += job.qty;
  to.inbound -= job.qty;
  robot.carrying = 0;
  job.status = 'done';
  job.doneAt = state.t;
  state.totals.done += 1;
  if (job.doneAt - job.createdAt <= world.RULES.onTimeSeconds) state.totals.onTime += 1;
  if (job.kind === 'kit') {
    state.totals.delivered += job.qty;
    log(state, 'info', `${robot.id} delivered ${job.qty} totes to ${world.zones.get(job.to).name}`, `job:${job.id}`);
  }
  robot.jobId = null;
  if (robot.battery < world.RULES.battery.low) {
    robot.needsCharge = true;
    log(state, 'warn', `${robot.id} battery ${Math.round(robot.battery)} %, going to charge`, `robot:${robot.id}`);
  }
  goHome(world, state, robot); // a new job or a charger can redirect it on the next step
}

function prune(world, state) {
  const done = state.jobs.filter((job) => job.status === 'done');
  if (done.length > world.RULES.keepJobs) {
    const drop = new Set(done.slice(0, done.length - world.RULES.keepJobs).map((job) => job.id));
    state.jobs = state.jobs.filter((job) => !drop.has(job.id));
  }
  const travel = 26; // s a box stays on the conveyor (see the scene)
  while (state.conveyor.length && state.t - state.conveyor[0].born > travel) state.conveyor.shift();
}

/** True when the robot is busy with a job. */
export const isWorking = (robot) => WORKING.has(robot.mode);
