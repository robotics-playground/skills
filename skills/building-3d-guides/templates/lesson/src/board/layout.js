import { pinRows } from '../data/catalog.js';
import { routeBoard } from './router.js';

// Perfboard layout on the 2.54 mm grid. Columns count from the left edge, rows from the back edge, both from 0.
// docs/wiring.md uses the same grid, 1-based. All LED plugs sit on the front edge.
export const COLUMNS = 19; // 48.3 mm
export const ROWS = 16; // 40.6 mm
// 6 columns per channel: base resistor, transistor, pulldown and the XH 2P plug fit side by side.
export const CHANNEL_WIDTH = 6;
export const channelColumn = (channel) => 1 + (channel - 1) * CHANNEL_WIDTH;

const PARTS_ROW = 4; // first row of the channel parts
export const ROW = {
  socket: 1, // J3, MCU module header
  powerTerminal: 2, // J4
  plugs: 11, // J1, J2
  busGnd: 13,
  bus12V: 14,
};
const FIRST_SOCKET_COLUMN = 1; // pin 1 of J3
const SOCKET_PINS = 10;
export const J4_COLUMNS = { plus: 15, ground: 17 };
// Mounting holes for M2 standoffs: two front corners and one back hole between J3 and J4.
// The rails stop one hole short of the side edges, so the standoffs clear them.
export const MOUNT_HOLES = { H1: [0, 15], H2: [18, 15], H3: [12, 0] };
export const MOUNT = {
  headDiameter: 4.0, // M2 pan head, ISO 7045 (datasheet)
  standoffHex: 3.5, // M2 brass hex standoff across flats (listing)
  standoffLength: 10, // (listing)
};

// Body outline on the top side, in holes. Values: resistor DIN0207 6.3 x 2.5 mm, TO-92 4.6 x 3.3 mm,
// XH housing (n-1) x 2.5 + 4.9 by 5.75 mm, KF301 10 x 7.6 mm (datasheets, typical).
const HOLE = 2.54;
const half = (millimetres) => millimetres / HOLE / 2;

function resistorPart(ref, value, column, firstRow, firstNet, secondNet) {
  // Lies along the rows, 4 holes (10.16 mm) between the leads.
  return {
    ref, type: 'resistor', value,
    pins: { a: [column, firstRow], b: [column, firstRow + 4] },
    nets: { a: firstNet, b: secondNet },
    body: { column: [column - half(2.5), column + half(2.5)], row: [firstRow + 2 - half(6.3), firstRow + 2 + half(6.3)] },
  };
}

function channelParts(channel) {
  const c = channelColumn(channel);
  const r = PARTS_ROW;
  const n = channel;
  return [
    resistorPart(`R${n}`, '470', c + 1, r, `PWM${n}_MCU`, `PWM${n}_BASE`),
    {
      // Pins along the rows, legs bent to the 2.54 mm grid. Flat face toward +column, so E is at the front.
      ref: `Q${n}`, type: 'transistor',
      pins: { C: [c + 3, r + 2], B: [c + 3, r + 3], E: [c + 3, r + 4] },
      nets: { C: `LED${n}_K`, B: `PWM${n}_BASE`, E: 'GND' },
      body: { column: [c + 3 - half(4.6), c + 3 + 1.0 / HOLE], row: [r + 3 - half(4.6), r + 3 + half(4.6)] },
    },
    resistorPart(`R${n + 2}`, '10k', c + 5, r + 1, `PWM${n}_BASE`, 'GND'),
    {
      ref: `J${n}`, type: 'xh', count: 2,
      pins: { 1: [c + 2, ROW.plugs], 2: [c + 3, ROW.plugs] },
      nets: { 1: '+12V', 2: `LED${n}_K` },
      body: { column: [c + 2.5 - half(7.4), c + 2.5 + half(7.4)], row: [ROW.plugs - half(5.75), ROW.plugs + half(5.75)] },
    },
  ];
}

/** MCU socket; pin nets come from the pin map, unused pins stay null and block wires. */
function socketPart(usedNets) {
  const pins = {};
  const nets = {};
  for (let pin = 1; pin <= SOCKET_PINS; pin += 1) {
    pins[pin] = [FIRST_SOCKET_COLUMN + pin - 1, ROW.socket];
    nets[pin] = null;
  }
  for (const row of pinRows) {
    if (!row['Socket pin'] || row['Socket pin'] === '-' || !usedNets.has(row.Net)) continue;
    nets[row['Socket pin'].split('-')[1]] = row.Net;
  }
  return {
    ref: 'J3', type: 'socket', pins, nets,
    body: { column: [FIRST_SOCKET_COLUMN - 0.5, FIRST_SOCKET_COLUMN + SOCKET_PINS - 0.5], row: [ROW.socket - 0.5, ROW.socket + 0.5] },
  };
}

function mountParts() {
  return Object.entries(MOUNT_HOLES).map(([ref, [column, row]]) => ({
    ref, type: 'mount',
    pins: { 1: [column, row] },
    nets: { 1: null },
    body: { column: [column - half(MOUNT.headDiameter), column + half(MOUNT.headDiameter)], row: [row - half(MOUNT.headDiameter), row + half(MOUNT.headDiameter)] },
  }));
}

function powerPart() {
  return {
    ref: 'J4', type: 'terminal',
    pins: { 1: [J4_COLUMNS.plus, ROW.powerTerminal], 2: [J4_COLUMNS.ground, ROW.powerTerminal] },
    nets: { 1: '+12V', 2: 'GND' },
    body: { column: [16 - half(10), 16 + half(10)], row: [ROW.powerTerminal - half(7.6), ROW.powerTerminal + half(7.6)] },
  };
}

// Order of routing: signals from the MCU first (longest), then local nets, then the supply taps.
function netOrder(net) {
  if (/_MCU$/.test(net)) return 0;
  if (/^(PWM|LED)/.test(net)) return 1;
  return 2;
}

const cache = new Map();

/**
 * Board layout and solder-side wiring, computed once per set of options.
 * options.channels: channel numbers. options.power: J4 terminal and the +12V bus.
 * Returns { parts, buses, wires, failures }.
 */
export function buildLayout(options = {}) {
  const key = JSON.stringify(options);
  if (!cache.has(key)) cache.set(key, computeLayout(options));
  return cache.get(key);
}

function computeLayout({ channels = [1, 2], power = true } = {}) {
  const channelPartList = channels.flatMap((channel) => channelParts(channel));
  const extra = power ? [powerPart()] : [];
  const usedNets = new Set([...channelPartList, ...extra].flatMap((part) => Object.values(part.nets)).filter(Boolean));
  usedNets.add('GND');
  const parts = [socketPart(usedNets), ...channelPartList, ...extra, ...mountParts()];

  const lastColumn = power ? COLUMNS - 2 : channelColumn(Math.max(...channels)) + CHANNEL_WIDTH - 1;
  const buses = [{ net: 'GND', points: [[1, ROW.busGnd], [lastColumn, ROW.busGnd]] }];
  if (power) buses.push({ net: '+12V', points: [[1, ROW.bus12V], [lastColumn, ROW.bus12V]] });

  const pads = parts.flatMap((part) => Object.entries(part.pins).map(([pin, [column, row]]) => ({ column, row, net: part.nets[pin] })));
  const groups = new Map();
  for (const pad of pads) {
    if (!pad.net) continue;
    if (!groups.has(pad.net)) groups.set(pad.net, []);
    groups.get(pad.net).push([pad.column, pad.row]);
  }
  const busNets = new Set(buses.map((bus) => bus.net));
  const nets = [...groups.entries()]
    .filter(([net, list]) => list.length > 1 || busNets.has(net))
    .sort(([first], [second]) => netOrder(first) - netOrder(second) || first.localeCompare(second, 'en', { numeric: true }))
    .map(([net, list]) => ({ net, pads: list }));

  const { wires, failures } = routeBoard({ columns: COLUMNS, rows: ROWS, pads, buses, nets });
  return { parts, buses, wires, failures };
}
