import * as THREE from 'three';
import { buildLayout, COLUMNS, J4_COLUMNS, ROW, ROWS } from '../board/layout.js';
import { cylinder, pinWorld, silkLabel } from './toon.js';
import { MCU_MODULE, mcuModule, perfboard } from './parts/boards.js';
import { femaleSocket, HEADER_PITCH, resistor, screwTerminal, transistor, xhHeader } from './parts/components.js';
import { NET_COLORS, wire } from './parts/wires.js';

const BOARD_THICKNESS = 1.6;
const SOCKET_HEIGHT = 8.5; // female header body (datasheet, typical)
const SIGNAL_RADIUS = 0.3; // thin solid wire
const POWER_RADIUS = 0.5; // 22 AWG
const POWER_NETS = new Set(['+12V', 'GND']);
const WIRE_Y = -BOARD_THICKNESS - 0.55;

// Resistor colour bands by value: 4-band 5 % codes.
const BANDS = {
  470: ['yellow', 'violet', 'brown', 'gold'],
  '10k': ['brown', 'black', 'orange', 'gold'],
};
const RESISTOR_ROLE = { 470: '470 Ω base resistor', '10k': '10 kΩ base pulldown' };

/** Local position of a hole (column, row) on the board; y is the height above the top surface. */
export function hole(column, row, y = 0) {
  return new THREE.Vector3((column - (COLUMNS - 1) / 2) * HEADER_PITCH, y, (row - (ROWS - 1) / 2) * HEADER_PITCH);
}

function centreOf(points) {
  const sum = points.reduce((total, [column, row]) => [total[0] + column, total[1] + row], [0, 0]);
  return [sum[0] / points.length, sum[1] / points.length];
}

/** Three.js model for one layout part, placed and turned to match its holes. Add a case per new part type. */
function partModel(entry) {
  const [column, row] = centreOf(Object.values(entry.pins));
  let model;
  let turn = 0;
  switch (entry.type) {
    case 'resistor':
      model = resistor(`${entry.ref} · ${RESISTOR_ROLE[entry.value]}`, BANDS[entry.value]);
      turn = -Math.PI / 2; // lead a (low row) toward the back
      break;
    case 'transistor':
      model = transistor(`${entry.ref} · 2N3904 NPN (E-B-C, flat face right)`);
      turn = Math.PI / 2; // E at the front row, flat face toward +column
      break;
    case 'xh':
      model = xhHeader(`${entry.ref} · LED plug XH ${entry.count}P: +12V, LED −`, entry.count);
      break;
    case 'terminal':
      model = screwTerminal(`${entry.ref} · KF301 screw terminal, 12 V in`);
      turn = Math.PI; // wire entries toward the back edge
      break;
    case 'socket':
      model = femaleSocket(`${entry.ref} · 1x${Object.keys(entry.pins).length} female socket for the MCU module`, Object.keys(entry.pins).length);
      break;
    default:
      throw new Error(`Unknown part type ${entry.type}`);
  }
  model.position.copy(hole(column, row));
  model.rotation.y = turn;
  return model;
}

function solderJoint() {
  const joint = cylinder(0.9, 0.35, 0.9, 0xc9ced6, 10, { edges: false });
  joint.position.y = -BOARD_THICKNESS - 0.45;
  return joint;
}

function netColor(net) {
  if (NET_COLORS[net]) return NET_COLORS[net];
  if (net.startsWith('LED')) return NET_COLORS.LED;
  return NET_COLORS.PWM;
}

/** Short route names the lesson scenes use for signal dots, e.g. pwm1, base1, led1. */
function routeName(net) {
  const match = net.match(/^(PWM|LED)(\d)_(MCU|BASE|K)$/);
  if (!match) return null;
  const [, kind, channel, end] = match;
  if (kind === 'LED') return `led${channel}`;
  return end === 'MCU' ? `pwm${channel}` : `base${channel}`;
}

/**
 * Board from the layout (src/board/layout.js): parts in their holes, solder-side wiring routed on the grid,
 * solder joints under every pin, MCU module in its socket. Same options as buildLayout.
 * Returns { group, parts, routes, anchors, setXray }.
 */
export function boardModel({ channels = [1, 2], power = true } = {}) {
  const layout = buildLayout({ channels, power });
  if (layout.failures.length) throw new Error(`Board routing failed: ${JSON.stringify(layout.failures)}`);
  const group = new THREE.Group();
  const parts = new Map();
  const routes = {};
  const anchors = {};

  const board = perfboard(`Perfboard, cut to ${COLUMNS} x ${ROWS} holes (${(COLUMNS * HEADER_PITCH).toFixed(0)} x ${(ROWS * HEADER_PITCH).toFixed(0)} mm)`, COLUMNS * HEADER_PITCH, ROWS * HEADER_PITCH);
  group.add(board);
  parts.set('PCB', board);

  for (const entry of layout.parts) {
    const model = partModel(entry);
    group.add(model);
    parts.set(entry.ref, model);
    for (const [column, row] of Object.values(entry.pins)) {
      const joint = solderJoint();
      joint.position.add(hole(column, row));
      group.add(joint);
    }
  }

  // MCU module sits in J3. Its body reaches back over the board edge, so it hides none of the channel parts.
  const socket = layout.parts.find((entry) => entry.ref === 'J3');
  const [socketColumn, socketRow] = centreOf(Object.values(socket.pins));
  const module = mcuModule('U1 · MCU module (example)', { name: 'MCU MODULE' });
  const socketCentre = hole(socketColumn, socketRow, SOCKET_HEIGHT + MCU_MODULE.standoff);
  module.position.set(socketCentre.x, socketCentre.y, socketCentre.z - MCU_MODULE.width / 2 + HEADER_PITCH);
  group.add(module);
  parts.set('U1', module);
  for (const name of ['usb', 'chip', 'led']) anchors[`U1.${name}`] = () => pinWorld(module, name);

  for (const route of [...layout.buses, ...layout.wires]) {
    const points = route.points.map(([column, row]) => hole(column, row, WIRE_Y));
    const tube = wire(points, netColor(route.net), POWER_NETS.has(route.net) ? POWER_RADIUS : SIGNAL_RADIUS, 0.6);
    group.add(tube);
    const name = routeName(route.net);
    if (name && !routes[name]) routes[name] = tube.userData.curve;
  }

  const labels = [];
  if (power) labels.push(['+12V', J4_COLUMNS.plus, ROW.powerTerminal + 2.2], ['GND', J4_COLUMNS.ground, ROW.powerTerminal + 2.2]);
  for (const channel of channels) {
    const plug = layout.parts.find((part) => part.ref === `J${channel}`);
    const [column] = centreOf(Object.values(plug.pins));
    labels.push([`LED${channel}`, column, ROW.plugs + 2.2]);
  }
  for (const [text, column, row] of labels) {
    const label = silkLabel(text, text.length * 1.6 + 1, 1.8);
    label.position.copy(hole(column, row, 0.04));
    group.add(label);
  }

  return { group, parts, routes, anchors, setXray: (on) => board.userData.setXray(on) };
}

/** Local point at the top centre of a part's bounding box. */
export function topOf(object) {
  const bounds = new THREE.Box3().setFromObject(object);
  return new THREE.Vector3((bounds.min.x + bounds.max.x) / 2, bounds.max.y, (bounds.min.z + bounds.max.z) / 2);
}
