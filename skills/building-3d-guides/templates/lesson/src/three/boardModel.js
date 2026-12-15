import * as THREE from 'three';
import { cylinder, silkLabel } from '@core/geometry.js';
import { panScrew, standoff } from '@core/hardware.js';
import { part, pinWorld } from '@core/part.js';
import { buildLayout, COLUMNS, J4_COLUMNS, MOUNT, ROW, ROWS } from '../board/layout.js';
import { MCU_MODULE, mcuModule, perfboard } from './parts/boards.js';
import { femaleSocket, HEADER_PITCH, resistor, resistorBands, screwTerminal, SOCKET_HEIGHT, transistor, xhHeader } from './parts/components.js';
import { NET_COLORS, wire } from './parts/wires.js';

const BOARD_THICKNESS = 1.6;
const SIGNAL_RADIUS = 0.3; // thin solid wire
const POWER_RADIUS = 0.5; // 22 AWG
const POWER_NETS = new Set(['+12V', 'GND']);
const WIRE_Y = -BOARD_THICKNESS - 0.55;

const RESISTOR_OHMS = { 470: 470, '10k': 10000 };
const RESISTOR_ROLE = { 470: '470 Ω base resistor', '10k': '10 kΩ base pulldown' };

// How far each kind of part moves in the exploded view (mm, board-local): layers by height, wires below.
const EXPLODE = { resistor: 8, transistor: 14, xh: 18, terminal: 18, socket: 12, module: 34, joints: -5, wires: -11, screw: 22, standoff: -18 };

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
  const { ref } = entry;
  let model;
  let turn = 0;
  switch (entry.type) {
    case 'resistor':
      model = resistor(`${ref} · ${RESISTOR_ROLE[entry.value]}`, resistorBands(RESISTOR_OHMS[entry.value]), { ref });
      turn = -Math.PI / 2; // lead a (low row) toward the back
      break;
    case 'transistor':
      model = transistor(`${ref} · 2N3904 NPN (E-B-C, flat face right)`, { ref });
      turn = Math.PI / 2; // E at the front row, flat face toward +column
      break;
    case 'xh':
      model = xhHeader(`${ref} · LED plug XH ${entry.count}P: +12V, LED −`, entry.count, { ref });
      break;
    case 'terminal':
      model = screwTerminal(`${ref} · KF301 screw terminal, 12 V in`, { ref });
      turn = Math.PI; // wire entries toward the back edge
      break;
    case 'socket':
      model = femaleSocket(`${ref} · 1x${Object.keys(entry.pins).length} female socket for the MCU module`, Object.keys(entry.pins).length, { ref });
      break;
    case 'mount':
      model = mountModel(ref);
      break;
    default:
      throw new Error(`Unknown part type ${entry.type}`);
  }
  model.position.copy(hole(column, row));
  model.rotation.y = turn;
  return model;
}

/** M2 pan head screw on top, brass standoff below the board. */
function mountModel(ref) {
  const group = part(`${ref} · M2 x 10 mm standoff + M2 x 5 screw`, {}, { ref });
  const screw = panScrew(`${ref} · M2 x 5 pan head screw`, { size: 'M2', length: 3.4 });
  screw.userData.ref = ref;
  const foot = standoff(`${ref} · M2 x ${MOUNT.standoffLength} mm brass standoff`, { size: 'M2', length: MOUNT.standoffLength });
  foot.userData.ref = ref;
  foot.position.y = -BOARD_THICKNESS;
  group.add(screw, foot);
  group.userData.explodeParts = [[screw, EXPLODE.screw], [foot, EXPLODE.standoff]];
  return group;
}

function solderJoint() {
  const joint = cylinder(0.9, 0.35, 0.9, 0xc9ced6, 10, { edges: false, kind: 'metal' });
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
 * solder joints under every pin, standoffs, MCU module in its socket, silkscreen labels. Same options as buildLayout.
 * Returns { group, parts: Map(ref -> part), joints: Map(ref -> group), wires: group, labels: group,
 *           routes, anchors, explode: [[object, [x, y, z]]], setXray }.
 */
export function boardModel({ channels = [1, 2], power = true } = {}) {
  const layout = buildLayout({ channels, power });
  if (layout.failures.length) throw new Error(`Board routing failed: ${JSON.stringify(layout.failures)}`);
  const group = new THREE.Group();
  const parts = new Map();
  const joints = new Map();
  const routes = {};
  const anchors = {};
  const explode = [];
  const lift = (object, y) => explode.push([object, [0, y, 0]]);

  const mountHoles = layout.parts.filter((entry) => entry.type === 'mount').map((entry) => {
    const [column, row] = entry.pins[1];
    const point = hole(column, row);
    return [point.x, point.z];
  });
  const board = perfboard(`PCB · perfboard, cut to ${COLUMNS} x ${ROWS} holes (${(COLUMNS * HEADER_PITCH).toFixed(0)} x ${(ROWS * HEADER_PITCH).toFixed(0)} mm)`,
    COLUMNS * HEADER_PITCH, ROWS * HEADER_PITCH, { mountHoles });
  group.add(board);
  parts.set('PCB', board);

  for (const entry of layout.parts) {
    const model = partModel(entry);
    group.add(model);
    parts.set(entry.ref, model);
    if (entry.type === 'mount') {
      for (const [object, y] of model.userData.explodeParts) lift(object, y);
      continue;
    }
    lift(model, EXPLODE[entry.type]);
    const jointGroup = new THREE.Group();
    jointGroup.name = `${entry.ref} joints`;
    for (const [column, row] of Object.values(entry.pins)) {
      const joint = solderJoint();
      joint.position.add(hole(column, row));
      jointGroup.add(joint);
    }
    group.add(jointGroup);
    joints.set(entry.ref, jointGroup);
    lift(jointGroup, EXPLODE.joints);
  }

  // MCU module sits in J3. Its body reaches back over the board edge, so it hides none of the channel parts.
  const socket = layout.parts.find((entry) => entry.ref === 'J3');
  const [socketColumn, socketRow] = centreOf(Object.values(socket.pins));
  const module = mcuModule('U1 · MCU module (example)', { name: 'MCU MODULE', ref: 'U1' });
  const socketCentre = hole(socketColumn, socketRow, SOCKET_HEIGHT + MCU_MODULE.standoff);
  module.position.set(socketCentre.x, socketCentre.y, socketCentre.z - MCU_MODULE.width / 2 + HEADER_PITCH);
  group.add(module);
  parts.set('U1', module);
  lift(module, EXPLODE.module);
  for (const name of ['usb', 'chip', 'led']) anchors[`U1.${name}`] = () => pinWorld(module, name);

  const wires = part('Solder-side wires (net colours: red +12V, black GND, orange PWM, blue LED −)');
  wires.name = 'wires';
  for (const route of [...layout.buses, ...layout.wires]) {
    const points = route.points.map(([column, row]) => hole(column, row, WIRE_Y));
    const tube = wire(points, netColor(route.net), POWER_NETS.has(route.net) ? POWER_RADIUS : SIGNAL_RADIUS, 0.6);
    tube.userData.label = `Wire · net ${route.net}`;
    wires.add(tube);
    const name = routeName(route.net);
    if (name && !routes[name]) routes[name] = tube.userData.curve;
  }
  group.add(wires);
  lift(wires, EXPLODE.wires);

  // Silkscreen (white marker): connector names, rails and every reference designator next to its part.
  const labels = new THREE.Group();
  labels.name = 'labels';
  const texts = [];
  if (power) texts.push(['+12V', J4_COLUMNS.plus, ROW.powerTerminal + 2.2], ['GND', J4_COLUMNS.ground, ROW.powerTerminal + 2.2]);
  for (const channel of channels) {
    const plug = layout.parts.find((entry) => entry.ref === `J${channel}`);
    const [column] = centreOf(Object.values(plug.pins));
    texts.push([`LED${channel}`, column, ROW.plugs + 2.2]);
  }
  for (const entry of layout.parts) {
    if (entry.type === 'mount' || entry.type === 'xh') continue;
    const [column, row] = centreOf(Object.values(entry.pins));
    // Each spot is a free top-side area next to the part (checked against the hole grid of layout.js).
    if (entry.type === 'resistor') texts.push([entry.ref, column, row - 2.9]);
    if (entry.type === 'transistor') texts.push([entry.ref, column, row + 2.1]);
    if (entry.type === 'socket') texts.push([entry.ref, column, row + 1.75]);
    if (entry.type === 'terminal') texts.push([entry.ref, column - 3.1, row]);
  }
  texts.push(['LED DIMMER · 2 CH', (COLUMNS - 1) / 2, ROWS - 1]);
  for (const [text, column, row] of texts) {
    const label = silkLabel(text, text.length * 1.25 + 1, 1.6);
    label.position.copy(hole(column, row, 0.04));
    labels.add(label);
  }
  group.add(labels);

  return { group, parts, joints, wires, labels, routes, anchors, explode, setXray: (on) => board.userData.setXray(on) };
}
