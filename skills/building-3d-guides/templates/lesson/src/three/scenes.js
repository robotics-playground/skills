import * as THREE from 'three';
import { radialVector } from '@core/explode.js';
import { pinWorld, topOf } from '@core/part.js';
import { LessonSceneBuilder } from './lessonBuilder.js';
import { machineScene } from './machineScene.js';
import { xhPlug } from './parts/components.js';
import { ledStrip, supplyBrick } from './parts/mechanical.js';
import { NET_COLORS } from './parts/wires.js';

const LEAD_COLORS = [0xd23c3c, 0x1f2024]; // XH plug wire 1 red (+12V), wire 2 black (LED −), docs/pinmap.csv
const STRIP_LENGTH = 100; // shortened for the view; real strip 200 mm (BOM)

const running = (state) => state.running && state.mcuPowered;

/**
 * LED strip in front of the board, plugged into J(channel) with a 2-wire lead; lights from the simulation.
 * Registers group `LED<channel>` (strip, plug, lead) and anchors `strip<n>`, `plug<n>`.
 */
export function addStripOnBoard(builder, board, channel, position) {
  const header = board.parts.get(`J${channel}`);
  const plug = xhPlug(`J${channel} plug · LED strip lead`, 2, { ref: `J${channel}` });
  plug.position.copy(header.position);
  board.group.add(plug);
  const strip = builder.add(ledStrip(`LED${channel} · LED strip ${channel}, 12 V, about 80 mA (estimate)`, STRIP_LENGTH, { ref: `LED${channel}` }), position);
  builder.root.updateMatrixWorld(true);
  const lead = pinWorld(strip, 'lead');
  const leads = LEAD_COLORS.map((color, index) => {
    const start = pinWorld(plug, `w${index + 1}`);
    const offset = (index - 0.5) * 2;
    // Leads leave toward the front edge first, so they do not hide the parts behind the plug.
    const tube = builder.wire([start, start.clone().add(new THREE.Vector3(0, 3, 0)), start.clone().add(new THREE.Vector3(0, 4, 10)), new THREE.Vector3(lead.x - 10, 3, lead.z + offset), lead.clone().add(new THREE.Vector3(0, 0, offset))], color, 0.45, 3);
    tube.userData.label = `LED${channel} lead · ${index === 0 ? 'red +12V' : 'black LED −'}`;
    return tube;
  });
  builder.onUpdate((_seconds, state) => strip.userData.setBrightness(state.channels[channel - 1].shown));
  builder.anchor(`strip${channel}`, () => topOf(strip));
  builder.anchor(`plug${channel}`, () => topOf(plug));
  builder.group(`LED${channel}`, strip, plug, ...leads);
  builder.explode(plug, [0, 22, 0]);
  builder.explode(strip, radialVector(strip.position, [0, 0, 0], { distance: 18 }));
  return strip;
}

/** Adapter behind the board, its lead into the J4 screw terminal. Group `PS1`, anchor `supply`. */
function addSupply(builder, board, position) {
  const brick = builder.add(supplyBrick('PS1 · 12 V 1 A adapter (example)', '12 V 1 A', { ref: 'PS1' }), position);
  builder.root.updateMatrixWorld(true);
  const terminal = board.parts.get('J4');
  const end = board.group.localToWorld(terminal.position.clone().add(new THREE.Vector3(0, 6, -4)));
  const lead = pinWorld(brick, 'lead');
  const cable = builder.wire([lead, lead.clone().add(new THREE.Vector3(20, 0, 0)), new THREE.Vector3(end.x, 6, end.z - 20), end], 0x23262c, 1.2, 6);
  cable.userData.label = 'PS1 lead · DC cable into J4';
  builder.anchorTop('supply', brick);
  builder.group('PS1', brick, cable);
  builder.explode(brick, radialVector(brick.position, [0, 0, 0], { distance: 22 }));
}

const SCENES = {
  system(simulation) {
    const builder = new LessonSceneBuilder();
    const board = builder.addBoard({});
    addSupply(builder, board, [-10, 0, -75]);
    addStripOnBoard(builder, board, 1, [-40, 0, 45]);
    addStripOnBoard(builder, board, 2, [-40, 0, 62]);
    for (const channel of [1, 2]) builder.boardDots(board, `pwm${channel}`, NET_COLORS.PWM, (state) => (running(state) ? 1 : 0));
    return builder.build(simulation, { radius: 95, polar: 52 });
  },

  channel(simulation) {
    const builder = new LessonSceneBuilder();
    const board = builder.addBoard({ channels: [1], power: false });
    addStripOnBoard(builder, board, 1, [-30, 0, 40]);
    builder.boardDots(board, 'pwm1', NET_COLORS.PWM, (state) => (running(state) ? 1 : 0));
    builder.boardDots(board, 'base1', NET_COLORS.PWM, (state) => (running(state) ? 1 : 0), 3);
    builder.boardDots(board, 'led1', NET_COLORS.LED, (state) => state.channels[0].ledAmps * 12, 3);
    return builder.build(simulation, { target: [0, 0, 18], radius: 48, polar: 40 });
  },

  board(simulation) {
    const builder = new LessonSceneBuilder();
    builder.addBoard({});
    return builder.build(simulation, { radius: 42, polar: 45 });
  },

  machine(simulation, assets) {
    return machineScene(simulation, assets);
  },
};

/** Scene content for a lesson id. `assets` holds loaded models, for example { machine }. */
export function buildScene(id, simulation, assets = {}) {
  const create = SCENES[id];
  if (!create) throw new Error(`No scene for lesson "${id}"`);
  return create(simulation, assets);
}
