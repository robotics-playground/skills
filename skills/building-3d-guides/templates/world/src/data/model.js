// Fleet Floor: seed data of the world. Pure data, no three.js, no DOM.
// The simulation (src/sim) reads it; the 3D scene (src/three) and the panels (src/ui) only show it.
// Change this file first when you adapt the shell to another project.

/**
 * @typedef {'A' | 'B'} SiteId
 *
 * @typedef {object} Site
 * @property {SiteId} id
 * @property {string} code        short code shown in pills ("AH-A")
 * @property {string} name        display name
 * @property {string} kind        building type, shown in the inspector
 * @property {string} address
 * @property {[number, number]} cols  first and last map column of the site (inclusive)
 * @property {[number, number]} rows  first and last map row of the site (inclusive)
 * @property {string} accent      roof / wall band colour of the building (CSS hex)
 *
 * @typedef {'rack' | 'station' | 'conveyor' | 'staging' | 'charger' | 'home'} ZoneKind
 *
 * @typedef {object} Zone
 * @property {string} id
 * @property {SiteId} site
 * @property {ZoneKind} kind
 * @property {string} name
 * @property {[number, number]} at     top-left map cell [col, row] of the footprint
 * @property {[number, number]} size   footprint in cells [cols, rows]
 * @property {[number, number]} [access]      lane cell where an AMR stops to work here
 * @property {[number, number]} [roadAccess]  road cell where the tugger stops (staging bays)
 * @property {number} [capacity]  totes it can hold (racks, staging, stations)
 * @property {number} [totes]     totes at the start
 * @property {number} [rate]      chargers: charge rate in % of battery per second (compressed time)
 * @property {'amr' | 'tugger'} [serves]  chargers: robot kind
 *
 * @typedef {object} RobotSpec
 * @property {string} id
 * @property {SiteId} site         the tugger belongs to B and drives the yard road
 * @property {'amr' | 'tugger'} kind
 * @property {string} model
 * @property {string} home       zone id of its parking spot (or charger for the tugger)
 * @property {number} batteryKwh battery capacity
 *
 * @typedef {object} Rules  numbers of the simulation (units: m, s, %)
 */

/** Edge of one map cell in metres. Cell (col, row) has its centre at x = col * CELL, z = row * CELL. */
export const CELL = 1.6;

// One map for the whole world, one character per cell (col = x, row = z).
//   > < ^ v  one-way lane (AMRs)        +  lane crossing (directions from the lanes that meet there)
//   =        tugger road (two-way)      R rack · P pick station · K conveyor · S staging bay
//   C        AMR charger (spur)         H home / parking spot (spur) · T tugger charger (spur off the road)
//   space    floor or yard, not driven
// Spur cells (C, H, T) are dead ends: only a robot sent there drives in, and it leaves the way it came.
// Three blocks, joined row by row: Assembly Hall A (columns 0-19), the yard road (20-29), Parts Store B (30-49).
const HALL_A = [
  '+<<<<<+<<<<<+<<<<+  ',
  'vRRRRR^RRRRRvRRRR^  ',
  'vRRRRR^RRRRRvRRRR^  ',
  '+>>>>>+>>>>>+>>>>+  ',
  'vCC HH^HH   v    ^SS',
  'v   H ^     v    ^SS',
  '+>>>>>+>>>>>+>>>>+  ',
  ' PP    PP    PP     ',
  ' KKKKKKKKKKKKKKKKK  ',
  '                    ',
];
const YARD = [
  '          ',
  '          ',
  '          ',
  '          ',
  '==========',
  '==========',
  '    T     ',
  '          ',
  '          ',
  '          ',
];
const STORE_B = [
  '  +<<<<<+<<<<<+<<<<+',
  '  vRRRRR^RRRRRvRRRR^',
  '  vRRRRR^RRRRRvRRRR^',
  '  +>>>>>+>>>>>+>>>>+',
  'SSv     ^RRRRRv    ^',
  'SSv     ^RRRRRv    ^',
  '  +<<<<<+<<<<<+<<<<+',
  '  vRRRRR^HHHH v CC ^',
  '  v     ^     v    ^',
  '  +>>>>>+>>>>>+>>>>+',
];
export const MAP = HALL_A.map((row, index) => row + YARD[index] + STORE_B[index]);

export const MAP_WIDTH = 50;
export const MAP_HEIGHT = MAP.length;

/** @type {Site[]} */
export const SITES = [
  {
    id: 'A', code: 'AH-A', name: 'Assembly Hall A', kind: 'Assembly hall · 3 pick stations',
    address: 'Bay 1–3, North Works', cols: [0, 19], rows: [0, 9], accent: '#2f5bea',
  },
  {
    id: 'B', code: 'PS-B', name: 'Parts Store B', kind: 'Parts store · 9 racks',
    address: 'Bay 7, North Works', cols: [30, 49], rows: [0, 9], accent: '#2f5bea',
  },
];

const rack = (id, site, name, at, size, access, totes) => ({ id, site, kind: 'rack', name, at, size, access, capacity: size[0] * 6, totes });
const home = (id, site, at, access) => ({ id, site, kind: 'home', name: `Parking ${id.slice(-2)}`, at, size: [1, 1], access });
const charger = (id, site, name, at, access, serves = 'amr', rate = 1.2) => ({ id, site, kind: 'charger', name, at, size: [1, 1], access, serves, rate });

/** @type {Zone[]} */
export const ZONES = [
  // Assembly Hall A: supermarket racks, three pick stations, a conveyor, chargers, parking and the inbound bay.
  rack('A-R1', 'A', 'Rack A1', [1, 1], [5, 1], [3, 0], 20),
  rack('A-R2', 'A', 'Rack A2', [7, 1], [5, 1], [9, 0], 18),
  rack('A-R3', 'A', 'Rack A3', [13, 1], [4, 1], [15, 0], 16),
  rack('A-R4', 'A', 'Rack A4', [1, 2], [5, 1], [3, 3], 19),
  rack('A-R5', 'A', 'Rack A5', [7, 2], [5, 1], [9, 3], 17),
  rack('A-R6', 'A', 'Rack A6', [13, 2], [4, 1], [15, 3], 14),
  { id: 'A-P1', site: 'A', kind: 'station', name: 'Pick station 1', at: [1, 7], size: [2, 1], access: [2, 6], capacity: 2, totes: 1 },
  { id: 'A-P2', site: 'A', kind: 'station', name: 'Pick station 2', at: [7, 7], size: [2, 1], access: [8, 6], capacity: 2, totes: 0 },
  { id: 'A-P3', site: 'A', kind: 'station', name: 'Pick station 3', at: [13, 7], size: [2, 1], access: [14, 6], capacity: 2, totes: 1 },
  { id: 'A-K1', site: 'A', kind: 'conveyor', name: 'Outbound conveyor', at: [1, 8], size: [17, 1] },
  { id: 'A-S1', site: 'A', kind: 'staging', name: 'Inbound bay A', at: [18, 4], size: [2, 2], access: [17, 4], roadAccess: [20, 4], capacity: 12, totes: 2 },
  charger('A-C1', 'A', 'Charger A1', [1, 4], [1, 3]),
  charger('A-C2', 'A', 'Charger A2', [2, 4], [2, 3]),
  home('A-H1', 'A', [4, 4], [4, 3]),
  home('A-H2', 'A', [5, 4], [5, 3]),
  home('A-H3', 'A', [7, 4], [7, 3]),
  home('A-H4', 'A', [8, 4], [8, 3]),
  home('A-H5', 'A', [4, 5], [4, 6]),

  // Parts Store B: dense racks, an outbound bay for the tugger, chargers and parking.
  rack('B-R1', 'B', 'Rack B1', [33, 1], [5, 1], [35, 0], 21),
  rack('B-R2', 'B', 'Rack B2', [39, 1], [5, 1], [41, 0], 22),
  rack('B-R3', 'B', 'Rack B3', [45, 1], [4, 1], [46, 0], 17),
  rack('B-R4', 'B', 'Rack B4', [33, 2], [5, 1], [35, 3], 20),
  rack('B-R5', 'B', 'Rack B5', [39, 2], [5, 1], [41, 3], 19),
  rack('B-R6', 'B', 'Rack B6', [45, 2], [4, 1], [46, 3], 16),
  rack('B-R7', 'B', 'Rack B7', [39, 4], [5, 1], [40, 3], 18),
  rack('B-R8', 'B', 'Rack B8', [39, 5], [5, 1], [43, 6], 20),
  rack('B-R9', 'B', 'Rack B9', [33, 7], [5, 1], [35, 6], 22),
  { id: 'B-S1', site: 'B', kind: 'staging', name: 'Outbound bay B', at: [30, 4], size: [2, 2], access: [32, 4], roadAccess: [29, 4], capacity: 12, totes: 5 },
  charger('B-C1', 'B', 'Charger B1', [46, 7], [46, 6]),
  charger('B-C2', 'B', 'Charger B2', [47, 7], [47, 6]),
  home('B-H1', 'B', [39, 7], [39, 6]),
  home('B-H2', 'B', [40, 7], [40, 6]),
  home('B-H3', 'B', [41, 7], [41, 6]),
  home('B-H4', 'B', [42, 7], [42, 6]),

  // Yard: the tugger (based at Parts Store B) charges at the side of the road.
  charger('Y-T1', 'B', 'Tugger charger', [24, 6], [24, 5], 'tugger', 0.9),
];

/** @type {RobotSpec[]} */
export const ROBOTS = [
  { id: 'A-01', site: 'A', kind: 'amr', model: 'TC-60 tote carrier', home: 'A-H1', batteryKwh: 1.1 },
  { id: 'A-02', site: 'A', kind: 'amr', model: 'TC-60 tote carrier', home: 'A-H2', batteryKwh: 1.1 },
  { id: 'A-03', site: 'A', kind: 'amr', model: 'TC-60 tote carrier', home: 'A-H3', batteryKwh: 1.1 },
  { id: 'A-04', site: 'A', kind: 'amr', model: 'TC-60 tote carrier', home: 'A-H4', batteryKwh: 1.1 },
  { id: 'A-05', site: 'A', kind: 'amr', model: 'TC-60 tote carrier', home: 'A-H5', batteryKwh: 1.1 },
  { id: 'B-01', site: 'B', kind: 'amr', model: 'TC-60 tote carrier', home: 'B-H1', batteryKwh: 1.1 },
  { id: 'B-02', site: 'B', kind: 'amr', model: 'TC-60 tote carrier', home: 'B-H2', batteryKwh: 1.1 },
  { id: 'B-03', site: 'B', kind: 'amr', model: 'TC-60 tote carrier', home: 'B-H3', batteryKwh: 1.1 },
  { id: 'B-04', site: 'B', kind: 'amr', model: 'TC-60 tote carrier', home: 'B-H4', batteryKwh: 1.1 },
  { id: 'T-01', site: 'B', kind: 'tugger', model: 'TG-3 tugger + 3 carts', home: 'Y-T1', batteryKwh: 4.8 },
];

/** Simulation rules. Units: metres, seconds, percent. */
export const RULES = {
  step: 0.1, // fixed simulation step (s)
  amr: { maxSpeed: 1.4, accel: 0.9, turnRate: 2.4 }, // m/s, m/s², rad/s (estimate, typical tote AMR)
  tugger: { maxSpeed: 1.8, accel: 0.6, turnRate: 1.6 },
  lookahead: 2, // cells reserved ahead of a driving robot
  replanAfter: 4, // s blocked before a robot looks for another way
  pickSeconds: 3.5,
  dropSeconds: 3,
  kitTotes: 6, // totes per tugger run (3 carts x 2)
  stationCycle: 80, // s a pick station needs per tote
  stationBuffer: 2, // totes a station wants on hand or on the way
  stagingTarget: 8, // outbound bay B is topped up to this
  maxPutaway: 2, // concurrent putaway jobs at site A
  receiveEvery: 30, // s between supplier totes arriving in a site B rack
  battery: {
    low: 30, // go to a charger after the job
    opportunity: 50, // idle robots below this charge when a charger is free
    full: 95,
    perMetre: { amr: 0.12, tugger: 0.08 }, // % per metre driven
    idlePerSecond: 0.004,
    workPerSecond: 0.03, // lift / dwell
  },
  onTimeSeconds: 180, // job done within this after it was created counts as on time
  throughputWindow: 900, // s of history behind the jobs/h figure
  clockStart: 8 * 3600 + 40 * 60, // 08:40:00 at t = 0
  keepJobs: 400, // finished jobs kept in the state (oldest dropped)
};
