// Read-only views of the simulation state. `deriveView` runs once per UI tick; KPI cards, the inspector,
// the job tracker, the ops table and the site switcher all read its result, so no number is computed twice.
// Pure functions, no DOM.
import { cellOf } from './grid.js';

/** Robot mode -> status pill. Tones: green (working at a zone), blue (driving), amber (energy), grey (idle). */
export const ROBOT_STATUS = {
  parked: { label: 'Idle', tone: 'grey', group: 'idle' },
  toHome: { label: 'Returning', tone: 'grey', group: 'idle' },
  toPick: { label: 'To pick', tone: 'blue', group: 'active' },
  picking: { label: 'Picking', tone: 'green', group: 'active' },
  toDrop: { label: 'To drop', tone: 'blue', group: 'active' },
  dropping: { label: 'Dropping', tone: 'green', group: 'active' },
  toCharger: { label: 'To charger', tone: 'amber', group: 'charging' },
  charging: { label: 'Charging', tone: 'amber', group: 'charging' },
};

export const JOB_STATUS = {
  queued: { label: 'Queued', tone: 'grey' },
  toPick: { label: 'To pick', tone: 'blue' },
  picking: { label: 'Picking', tone: 'green' },
  toDrop: { label: 'To drop', tone: 'blue' },
  dropping: { label: 'Dropping', tone: 'green' },
  done: { label: 'Done', tone: 'green' },
};

export const JOB_KIND = {
  tote: 'Tote to station',
  putaway: 'Put away',
  outbound: 'Stage for tugger',
  kit: 'Tugger run',
};

/** Steps of the job tracker, in order. */
export const JOB_STEPS = [
  { key: 'assigned', label: 'Assigned' },
  { key: 'toPick', label: 'To pick' },
  { key: 'picked', label: 'Picked' },
  { key: 'toDrop', label: 'To drop' },
  { key: 'done', label: 'Done' },
];

// Index of the active tracker step per job status (5 = all done, -1 = none started).
const ACTIVE_STEP = { queued: -1, toPick: 1, picking: 2, toDrop: 3, dropping: 4, done: 5 };

/** Job code as shown everywhere: J-0042. */
export const jobCode = (id) => `J-${String(id).padStart(4, '0')}`;

/** Clock text hh:mm:ss for simulation time `t` (s). */
export function clockText(world, t) {
  const total = Math.floor(world.RULES.clockStart + t) % 86400;
  const pad = (n) => String(n).padStart(2, '0');
  return `${pad(Math.floor(total / 3600))}:${pad(Math.floor((total % 3600) / 60))}:${pad(total % 60)}`;
}

/** Short clock hh:mm. */
export const clockShort = (world, t) => clockText(world, t).slice(0, 5);

function robotSpec(world, id) {
  return world.ROBOTS.find((spec) => spec.id === id);
}

/** Where a robot is, in words: a zone it works at, its spur, or the lane cell. */
export function locationOf(world, robot) {
  const cell = robot.held[0];
  for (const zone of world.ZONES) {
    if ((zone.kind === 'charger' || zone.kind === 'home') && world.key(zone.at) === cell) return zone.name;
  }
  for (const zone of world.ZONES) {
    if (zone.access && world.key(zone.access) === cell) return `At ${zone.name}`;
    if (zone.roadAccess && world.key(zone.roadAccess) === cell) return `At ${zone.name}`;
  }
  const [col, row] = cellOf(cell, world.graph);
  if (world.graph.road.has(cell)) return `Yard road ${col}/${row}`;
  return `Lane ${col}/${row}`;
}

/** Seconds a robot needs to drive its remaining route (rough: cells x cell size / top speed). */
export function routeSeconds(world, robot) {
  return (robot.route.length * world.CELL) / world.RULES[robot.kind].maxSpeed;
}

function zoneDistanceSeconds(world, job, kind) {
  const from = world.zones.get(job.from);
  const to = world.zones.get(job.to);
  const [a, b] = [cellOf(world.accessKey(from, kind), world.graph), cellOf(world.accessKey(to, kind), world.graph)];
  return ((Math.abs(a[0] - b[0]) + Math.abs(a[1] - b[1])) * world.CELL * 1.4) / world.RULES[kind].maxSpeed;
}

/**
 * Tracker steps of a job: [{ key, label, state: 'done' | 'active' | 'pending', at: seconds | null, eta: boolean }].
 * Done steps carry their time; pending steps an estimate (`eta: true`).
 */
export function jobSteps(world, state, job) {
  const robot = job.robotId ? state.robots.find((candidate) => candidate.id === job.robotId) : null;
  const kind = job.kind === 'kit' ? 'tugger' : 'amr';
  const dwellPick = kind === 'tugger' ? job.qty * 1.2 : world.RULES.pickSeconds;
  const dwellDrop = kind === 'tugger' ? job.qty * 1.2 : world.RULES.dropSeconds;
  const dwellLeft = Math.max(0, robot?.dwell ?? 0);
  let picked = job.pickedAt;
  if (picked === null) {
    const drive = job.status === 'toPick' && robot ? routeSeconds(world, robot) : job.status === 'picking' ? 0 : zoneDistanceSeconds(world, job, kind);
    picked = state.t + drive + (job.status === 'picking' ? dwellLeft : dwellPick);
  }
  let done = job.doneAt;
  if (done === null) {
    const drive = job.status === 'toDrop' && robot ? routeSeconds(world, robot) : job.status === 'dropping' ? 0 : zoneDistanceSeconds(world, job, kind);
    done = Math.max(picked, state.t) + drive + (job.status === 'dropping' ? dwellLeft : dwellDrop);
  }
  const at = { assigned: job.assignedAt, toPick: job.assignedAt, picked, toDrop: job.pickedAt ?? picked, done };
  const known = { assigned: job.assignedAt, toPick: job.assignedAt, picked: job.pickedAt, toDrop: job.pickedAt, done: job.doneAt };
  const current = ACTIVE_STEP[job.status];
  return JOB_STEPS.map((stepInfo, index) => ({
    ...stepInfo,
    state: index < current ? 'done' : index === current ? 'active' : 'pending',
    at: job.status === 'queued' && stepInfo.key !== 'done' && stepInfo.key !== 'picked' ? null : at[stepInfo.key],
    eta: known[stepInfo.key] === null,
  }));
}

/** 0..1 progress of a job (phases with the dwell inside them). */
export function jobProgress(world, state, job) {
  if (job.status === 'done') return 1;
  if (job.status === 'queued') return 0;
  const robot = state.robots.find((candidate) => candidate.id === job.robotId);
  const dwellTotal = job.kind === 'kit' ? job.qty * 1.2 : job.status === 'picking' ? world.RULES.pickSeconds : world.RULES.dropSeconds;
  const dwellPart = robot ? 1 - Math.max(0, robot.dwell) / dwellTotal : 0;
  return { toPick: 0.15, picking: 0.25 + 0.2 * dwellPart, toDrop: 0.55, dropping: 0.75 + 0.2 * dwellPart }[job.status];
}

/** Rack fill of a site: { stock, capacity, percent }. */
export function siteStock(world, state, siteId) {
  let stock = 0;
  let capacity = 0;
  for (const zone of world.ZONES) {
    if (zone.site !== siteId || zone.kind !== 'rack') continue;
    stock += state.zones[zone.id].totes;
    capacity += zone.capacity;
  }
  return { stock, capacity, percent: capacity ? Math.round((stock / capacity) * 100) : 0 };
}

/**
 * KPI figures of one site: throughput (jobs/h over RULES.throughputWindow), on-time % of those jobs,
 * robots by group, rack stock.
 */
export function siteKpis(world, state, siteId) {
  const { throughputWindow, onTimeSeconds } = world.RULES;
  const since = state.t - throughputWindow;
  const finished = state.jobs.filter((job) => job.status === 'done' && job.site === siteId && job.doneAt > since);
  const span = Math.min(throughputWindow, Math.max(state.t, 60));
  const onTime = finished.filter((job) => job.doneAt - job.createdAt <= onTimeSeconds).length;
  const robots = state.robots.filter((robot) => robot.site === siteId);
  const count = (group) => robots.filter((robot) => ROBOT_STATUS[robot.mode].group === group).length;
  return {
    throughput: Math.round((finished.length * 3600) / span),
    finished: finished.length,
    onTime: finished.length ? Math.round((onTime / finished.length) * 1000) / 10 : null,
    robots: robots.length,
    active: count('active'),
    charging: count('charging'),
    idle: count('idle'),
    queued: state.jobs.filter((job) => job.site === siteId && job.status === 'queued').length,
    ...siteStock(world, state, siteId),
  };
}

function robotRow(world, state, robot) {
  const status = ROBOT_STATUS[robot.mode];
  const job = robot.jobId === null ? null : state.jobs.find((candidate) => candidate.id === robot.jobId);
  return {
    ref: `robot:${robot.id}`, id: robot.id, kind: robot.kind, model: robotSpec(world, robot.id).model, site: robot.site,
    status: status.label, tone: status.tone, group: status.group, battery: robot.battery, speed: robot.v,
    location: locationOf(world, robot), job: job ? jobCode(job.id) : null, jobRef: job ? `job:${job.id}` : null,
    task: job ? `${world.zones.get(job.from).name} → ${world.zones.get(job.to).name}` : status.label,
    progress: job ? jobProgress(world, state, job) : null, carrying: robot.carrying, odometer: robot.odometer,
  };
}

function jobRow(world, state, job) {
  const status = JOB_STATUS[job.status];
  return {
    ref: `job:${job.id}`, id: job.id, code: jobCode(job.id), kind: job.kind, kindLabel: JOB_KIND[job.kind], site: job.site,
    from: world.zones.get(job.from).name, to: world.zones.get(job.to).name, fromId: job.from, toId: job.to, qty: job.qty,
    robot: job.robotId, status: status.label, tone: status.tone, progress: jobProgress(world, state, job),
    age: (job.doneAt ?? state.t) - job.createdAt, createdAt: job.createdAt, doneAt: job.doneAt,
    late: (job.doneAt ?? state.t) - job.createdAt > world.RULES.onTimeSeconds,
  };
}

function chargerRow(world, state, zone) {
  const z = state.zones[zone.id];
  const robot = z.robotId ? state.robots.find((candidate) => candidate.id === z.robotId) : null;
  const charging = robot?.mode === 'charging' && robot.chargerId === zone.id;
  return {
    ref: `zone:${zone.id}`, id: zone.id, name: zone.name, site: zone.site, serves: zone.serves, rate: zone.rate,
    robot: robot?.id ?? null, battery: robot ? robot.battery : null,
    status: charging ? 'Charging' : robot ? 'Reserved' : 'Free', tone: charging ? 'amber' : robot ? 'blue' : 'grey',
    sessions: z.sessions, energyKwh: z.energyKwh,
    sessionSeconds: charging && z.sessionStart !== null ? state.t - z.sessionStart : null,
  };
}

/**
 * Everything the panels show for `siteId`, computed once: clock, site list with occupancy, KPIs per site,
 * table rows (robots, jobs, chargers) for the site, the full lists for the inspector, alerts.
 */
export function deriveView(world, state, siteId) {
  const sites = world.SITES.map((site) => {
    const kpis = siteKpis(world, state, site.id);
    return { ...site, kpis, occupancy: kpis.percent };
  });
  const robots = state.robots.map((robot) => robotRow(world, state, robot));
  const jobs = state.jobs.map((job) => jobRow(world, state, job));
  const chargers = world.ZONES.filter((zone) => zone.kind === 'charger').map((zone) => chargerRow(world, state, zone));
  const openJobs = jobs.filter((job) => job.site === siteId && job.status !== 'Done');
  const recentDone = jobs.filter((job) => job.site === siteId && job.status === 'Done').slice(-12).reverse();
  return {
    t: state.t,
    clock: clockText(world, state.t),
    siteId,
    site: sites.find((site) => site.id === siteId),
    sites,
    kpis: sites.find((site) => site.id === siteId).kpis,
    robots,
    jobs,
    chargers,
    table: {
      robots: robots.filter((row) => row.site === siteId),
      jobs: [...openJobs, ...recentDone],
      chargers: chargers.filter((row) => row.site === siteId),
    },
    events: state.events,
  };
}
