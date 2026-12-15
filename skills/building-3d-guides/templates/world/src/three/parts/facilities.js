// Fixed equipment of the floor: racks, pick stations, chargers, staging bays, conveyor. Built in code. Units: m.
// Each builder returns { group, update(state-ish) } with the group centred on its zone (local +X along the zone).
import * as THREE from 'three';
import { cachedGeometry, cylinder, decal, roundedBox, sphere, textTexture } from '@core/geometry.js';
import { instanced, setVisibleCount } from '@core/instancing.js';
import { material } from '@core/materials.js';
import { cssHex, PALETTE } from '../palette.js';

const named = (object, name) => {
  object.name = name;
  return object;
};
const boxGeometry = (w, h, d) => cachedGeometry(`box:${w}:${h}:${d}`, () => new THREE.BoxGeometry(w, h, d));
const roundGeometry = (key, create) => cachedGeometry(key, create);

/** Text plate texture: dark text on white, or `fg` on `bg`. */
export function labelTexture(text, { width = 256, height = 96, fg = '#1d2433', bg = '#ffffff', weight = 800, size = 0.62, radius = 14 } = {}) {
  return textTexture((context, w, h) => {
    if (bg) {
      context.fillStyle = bg;
      context.beginPath();
      context.roundRect(2, 2, w - 4, h - 4, radius);
      context.fill();
    }
    context.fillStyle = fg;
    context.font = `${weight} ${Math.round(h * size)}px Inter, sans-serif`;
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.fillText(text, w / 2, h / 2 + 2);
  }, width, height);
}

/** Upright sign plate (faces +Z) with a text decal on both faces. */
function signPlate(text, width, height, name = 'Sign') {
  const group = named(new THREE.Group(), name);
  const plate = named(roundedBox(width, height, 0.03, PALETTE.white, { radius: 0.02, kind: 'plastic' }), 'Sign plate');
  group.add(plate);
  const texture = labelTexture(text, { width: 256, height: Math.round((256 * height) / width) });
  for (const side of [1, -1]) {
    const face = decal(texture, width * 0.92, height * 0.86);
    face.rotation.set(0, side > 0 ? 0 : Math.PI, 0);
    face.position.z = side * 0.0165;
    group.add(face);
  }
  return group;
}

// ---------------------------------------------------------------- tote instances

const TOTE_W = 0.6;
const TOTE_H = 0.28;
const TOTE_D = 0.4;

/**
 * Totes as three instanced meshes (body, dark opening, handle slots) at `slots` ([x, y, z] of the tote base).
 * Returns { group, setCount(n) }: the first n slots show a tote.
 */
export function toteInstances(slots, { colors = PALETTE.totes, seed = 0 } = {}) {
  const group = named(new THREE.Group(), 'Totes');
  const body = instanced(roundGeometry('tote-body', () => new THREE.BoxGeometry(TOTE_W, TOTE_H, TOTE_D)), material(0xffffff, { kind: 'plastic' }),
    slots.map((slot, index) => ({ position: [slot[0], slot[1] + TOTE_H / 2, slot[2]], color: colors[(index * 7 + seed) % colors.length] })));
  body.name = 'Tote bodies';
  const opening = instanced(boxGeometry(TOTE_W - 0.06, 0.012, TOTE_D - 0.06), material(0x22304d, { kind: 'matte' }),
    slots.map((slot) => ({ position: [slot[0], slot[1] + TOTE_H + 0.002, slot[2]] })), { shadows: false });
  opening.name = 'Tote openings';
  const handles = instanced(boxGeometry(0.012, 0.04, 0.14), material(0x22304d, { kind: 'matte' }),
    slots.flatMap((slot) => [-1, 1].map((side) => ({ position: [slot[0] + side * (TOTE_W / 2 + 0.003), slot[1] + TOTE_H - 0.06, slot[2]] }))), { shadows: false });
  handles.name = 'Tote handle slots';
  group.add(body, opening, handles);
  return {
    group,
    setCount(count) {
      setVisibleCount(body, count);
      setVisibleCount(opening, count);
      setVisibleCount(handles, count * 2);
    },
  };
}

// ---------------------------------------------------------------- rack

const LEVELS = [0.14, 0.76, 1.38]; // deck heights // (estimate, light-duty tote racking)

/** Tote rack of `bays` bays (CELL wide), three levels, two totes per bay and level. */
export function buildRack(zone, cell) {
  const bays = zone.size[0];
  const length = bays * cell;
  const depth = 0.9;
  const group = new THREE.Group();
  const x0 = -length / 2;

  const posts = [];
  const braces = [];
  for (let i = 0; i <= bays; i += 1) {
    const x = x0 + i * cell + (i === 0 ? 0.04 : i === bays ? -0.04 : 0);
    for (const z of [-depth / 2, depth / 2]) posts.push({ position: [x, 1.0, z] });
    braces.push({ position: [x, 0.55, 0], rotation: [0.9, 0, 0] }, { position: [x, 1.35, 0], rotation: [-0.9, 0, 0] });
  }
  const uprights = instanced(boxGeometry(0.07, 2.0, 0.07), material(PALETTE.rackUpright, { kind: 'paint' }), posts);
  uprights.name = 'Uprights';
  const bracing = instanced(boxGeometry(0.03, 0.03, 0.95), material(PALETTE.rackUpright, { kind: 'paint' }), braces, { shadows: false });
  bracing.name = 'Frame bracing';
  const feet = instanced(boxGeometry(0.14, 0.02, 0.14), material(PALETTE.steel, { kind: 'metal' }), posts.map((post) => ({ position: [post.position[0], 0.01, post.position[2]] })), { shadows: false });
  feet.name = 'Base plates';

  const beamPlaces = [];
  const deckPlaces = [];
  const slots = [];
  for (const y of LEVELS) {
    for (let bay = 0; bay < bays; bay += 1) {
      const cx = x0 + (bay + 0.5) * cell;
      for (const z of [-depth / 2, depth / 2]) beamPlaces.push({ position: [cx, y - 0.05, z] });
      deckPlaces.push({ position: [cx, y, 0] });
    }
  }
  // Slot order: bottom level first, so a low stock still shows totes at eye level of the robots.
  for (const y of LEVELS) for (let bay = 0; bay < bays; bay += 1) for (const dx of [-0.36, 0.36]) slots.push([x0 + (bay + 0.5) * cell + dx, y + 0.012, 0]);
  const beams = instanced(boxGeometry(cell - 0.07, 0.09, 0.05), material(PALETTE.rackBeam, { kind: 'paint' }), beamPlaces);
  beams.name = 'Beams';
  const decks = instanced(boxGeometry(cell - 0.08, 0.024, depth - 0.02), material(PALETTE.rackDeck, { kind: 'metal' }), deckPlaces, { shadows: false });
  decks.name = 'Wire decks';
  const totes = toteInstances(slots, { seed: zone.id.charCodeAt(zone.id.length - 1) });

  const sign = signPlate(zone.name.replace('Rack ', ''), 0.42, 0.22, 'Rack sign');
  sign.position.set(x0 + 0.04, 2.15, 0);
  sign.rotation.y = Math.PI / 2;
  group.add(uprights, bracing, feet, beams, decks, totes.group, sign);
  return { group, update: (count) => totes.setCount(count) };
}

// ---------------------------------------------------------------- pick station

function screenTexture(title) {
  return textTexture((context, w, h) => {
    context.fillStyle = '#1d2433';
    context.fillRect(0, 0, w, h);
    context.fillStyle = cssHex(PALETTE.accent);
    context.fillRect(0, 0, w, 34);
    context.fillStyle = '#ffffff';
    context.font = '700 22px Inter, sans-serif';
    context.fillText(title, 12, 24);
    context.fillStyle = '#8fd19e';
    context.font = '800 54px Inter, sans-serif';
    context.fillText('PICK 2', 14, 100);
    context.fillStyle = '#c9d0e6';
    context.font = '500 22px Inter, sans-serif';
    context.fillText('→ bin 14 · order 5521', 14, 140);
  }, 320, 180);
}

/** Pick station: bench with tote positions, monitor on an arm, light curtain, pick-to-light bar, operator. */
export function buildStation(zone, cell, code) {
  const width = zone.size[0] * cell;
  const group = new THREE.Group();
  // Robot side is -Z (the lane), operator side +Z.
  const mat = named(roundedBox(width - 0.3, 0.02, 0.7, PALETTE.dark, { radius: 0.01, kind: 'rubber' }), 'Anti-fatigue mat');
  mat.position.set(0, 0.01, 0.45);
  const top = named(roundedBox(width - 0.6, 0.05, 0.62, 0xdfe3ee, { radius: 0.015, kind: 'plastic' }), 'Bench top');
  top.position.set(0, 0.86, -0.18);
  const shelf = named(roundedBox(width - 0.7, 0.03, 0.5, PALETTE.steel, { radius: 0.01, kind: 'metal' }), 'Lower shelf');
  shelf.position.set(0, 0.25, -0.18);
  group.add(mat, top, shelf);
  for (const x of [-(width - 0.7) / 2, (width - 0.7) / 2]) {
    for (const z of [-0.44, 0.08]) {
      const leg = named(roundedBox(0.05, 0.84, 0.05, PALETTE.steel, { radius: 0.01, kind: 'metal' }), 'Bench leg');
      leg.position.set(x, 0.42, z);
      group.add(leg);
    }
  }
  // Pick-to-light bar along the operator edge.
  const bar = named(roundedBox(width - 0.7, 0.05, 0.04, PALETTE.dark, { radius: 0.01 }), 'Pick-to-light bar');
  bar.position.set(0, 0.91, 0.13);
  group.add(bar);
  const lights = instanced(boxGeometry(0.08, 0.02, 0.02), new THREE.MeshBasicMaterial({ color: 0xffffff }),
    Array.from({ length: 8 }, (_, i) => ({ position: [-(width - 0.9) / 2 + (i * (width - 0.9)) / 7, 0.92, 0.152], color: i === 2 ? PALETTE.green : 0x5a6274 })), { shadows: false });
  lights.name = 'Pick lights';
  group.add(lights);

  // Monitor on an arm, facing the operator.
  const pole = named(cylinder(0.025, 0.025, 0.7, PALETTE.steel, 12, { kind: 'metal' }), 'Monitor pole');
  pole.position.set(width / 2 - 0.45, 1.22, -0.4);
  const screen = named(roundedBox(0.56, 0.34, 0.04, PALETTE.dark, { radius: 0.015, kind: 'plastic' }), 'Monitor');
  screen.position.set(width / 2 - 0.45, 1.5, -0.36);
  screen.rotation.x = -0.12;
  const display = decal(screenTexture(`${code} · picking`), 0.5, 0.29);
  display.name = 'Monitor screen';
  display.rotation.set(-0.12, 0, 0);
  display.position.set(width / 2 - 0.45, 1.5, -0.337);
  group.add(pole, screen, display);

  // Light curtain posts on the robot side (yellow/black), with a light strip that turns amber while a robot works.
  const curtainMaterial = new THREE.MeshBasicMaterial({ color: PALETTE.green });
  for (const x of [-(width / 2 - 0.2), width / 2 - 0.2]) {
    const post = named(roundedBox(0.06, 1.5, 0.06, PALETTE.yellow, { radius: 0.01, kind: 'paint' }), 'Light curtain post');
    post.position.set(x, 0.75, -0.62);
    const strip = named(new THREE.Mesh(boxGeometry(0.02, 1.3, 0.066), curtainMaterial), 'Light curtain beam strip');
    strip.position.set(x, 0.78, -0.62);
    const cap = named(roundedBox(0.08, 0.04, 0.08, PALETTE.dark, { radius: 0.01 }), 'Post cap');
    cap.position.set(x, 1.52, -0.62);
    group.add(post, strip, cap);
  }

  // Operator (simple toy figure for scale, 1.7 m).
  const operator = named(new THREE.Group(), 'Operator');
  const legs = named(cylinder(0.13, 0.12, 0.8, 0x3b4a6b, 16, { kind: 'matte' }), 'Operator legs');
  legs.position.y = 0.4;
  const torso = named(roundedBox(0.42, 0.6, 0.26, PALETTE.amber, { radius: 0.1, kind: 'matte' }), 'Hi-vis vest');
  torso.position.y = 1.12;
  const head = named(sphere(0.12, 0xf1c9a5, { kind: 'matte' }), 'Operator head');
  head.position.y = 1.56;
  const cap = named(sphere(0.125, PALETTE.accent, { kind: 'plastic' }), 'Cap');
  cap.scale.set(1, 0.55, 1);
  cap.position.y = 1.62;
  operator.add(legs, torso, head, cap);
  operator.position.set(-0.2, 0, 0.5);
  operator.rotation.y = Math.PI;
  group.add(operator);

  const sign = signPlate(code, 0.5, 0.26, 'Station sign');
  sign.position.set(-(width / 2 - 0.2), 1.75, -0.62);
  group.add(sign);

  // Totes waiting on the bench (0..2).
  const totes = toteInstances([[-0.5, 0.885, -0.2], [0.25, 0.885, -0.2]], { seed: 1 });
  group.add(totes.group);
  return {
    group,
    update(count, busy) {
      totes.setCount(count);
      curtainMaterial.color.setHex(busy ? PALETTE.amber : PALETTE.green);
    },
  };
}

// ---------------------------------------------------------------- charger

/** Dock charger at the end of a spur cell: housing, contact plates, status LED, bollards. Local +X = into the spur. */
export function buildCharger(zone, label, { tugger = false } = {}) {
  const group = new THREE.Group();
  const scale = tugger ? 1.4 : 1;
  const plate = named(roundedBox(1.25, 0.012, 0.95 * scale, 0x6b7489, { radius: 0.01, kind: 'matte' }), 'Floor plate');
  plate.position.set(0, 0.006, 0);
  const housing = named(roundedBox(0.22, 0.6 * scale, 0.46 * scale, PALETTE.white, { radius: 0.04, kind: 'plastic' }), 'Charger housing');
  housing.position.set(0.66, 0.3 * scale, 0);
  const stripe = named(roundedBox(0.225, 0.06, 0.465 * scale, PALETTE.accent, { radius: 0.01, kind: 'paint' }), 'Housing stripe');
  stripe.position.set(0.66, 0.46 * scale, 0);
  const bracket = named(roundedBox(0.08, 0.06, 0.34, PALETTE.dark, { radius: 0.01 }), 'Contact bracket');
  bracket.position.set(0.53, 0.06, 0);
  group.add(plate, housing, stripe, bracket);
  for (const side of [-1, 1]) {
    const contact = named(roundedBox(0.04, 0.035, 0.1, PALETTE.copper, { radius: 0.006, kind: 'gold' }), 'Contact plate');
    contact.position.set(0.5, 0.06, side * 0.12);
    const bollard = named(cylinder(0.05, 0.05, 0.7, PALETTE.yellow, 16, { kind: 'paint' }), 'Bollard');
    bollard.position.set(0.66, 0.35, side * (0.42 * scale + 0.1));
    const band = named(cylinder(0.052, 0.052, 0.08, PALETTE.dark, 16), 'Bollard band');
    band.position.set(0.66, 0.55, side * (0.42 * scale + 0.1));
    group.add(contact, bollard, band);
  }
  const ledMaterial = new THREE.MeshBasicMaterial({ color: PALETTE.grey });
  const led = named(new THREE.Mesh(roundGeometry('charger-led', () => new THREE.SphereGeometry(0.035, 12, 8)), ledMaterial), 'Status LED');
  led.position.set(0.54, 0.54 * scale, 0);
  const display = decal(labelTexture(label, { width: 192, height: 96, fg: '#ffffff', bg: '#1d2433', size: 0.5 }), 0.3 * scale, 0.15 * scale);
  display.name = 'Charger display';
  display.rotation.set(0, -Math.PI / 2, 0);
  display.position.set(0.548, 0.34 * scale, 0);
  const conduit = named(cylinder(0.025, 0.025, 0.6, PALETTE.dark, 10, { kind: 'rubber' }), 'Power conduit');
  conduit.position.set(0.8, 0.3, 0.12);
  group.add(led, display, conduit);
  return {
    group,
    update(status) {
      ledMaterial.color.setHex(status === 'Charging' ? PALETTE.amber : status === 'Reserved' ? PALETTE.accent : PALETTE.green);
    },
  };
}

// ---------------------------------------------------------------- staging bay

/** Staging bay: two dollies with up to `capacity` totes, a floor sign. */
export function buildStaging(zone, cell) {
  const group = new THREE.Group();
  const slots = [];
  for (const dollyZ of [-0.75, 0.75]) {
    const dolly = named(roundedBox(1.9, 0.06, 1.0, PALETTE.accent, { radius: 0.02, kind: 'paint' }), 'Dolly deck');
    dolly.position.set(0, 0.12, dollyZ);
    group.add(dolly);
    for (const [x, z] of [[-0.85, -0.4], [-0.85, 0.4], [0.85, -0.4], [0.85, 0.4]]) {
      const wheel = named(cylinder(0.045, 0.045, 0.03, PALETTE.rubber, 12, { kind: 'rubber' }), 'Dolly caster');
      wheel.rotation.x = Math.PI / 2;
      wheel.position.set(x, 0.045, dollyZ + z);
      group.add(wheel);
    }
    for (const level of [0, 1]) for (const x of [-0.62, 0, 0.62]) slots.push([x, 0.15 + level * (TOTE_H + 0.01), dollyZ]);
  }
  // Fill order: bottom level of both dollies first.
  slots.sort((a, b) => a[1] - b[1]);
  const totes = toteInstances(slots, { seed: 3 });
  group.add(totes.group);
  return { group, update: (count) => totes.setCount(count) };
}

// ---------------------------------------------------------------- conveyor

/**
 * Roller conveyor along local X, `length` m long, top at 0.75 m. Rollers and legs are instanced.
 * update(items, t, from(x)) places cardboard boxes: items = [{ x }] in local metres from the start.
 */
export function buildConveyor(length) {
  const group = new THREE.Group();
  const height = 0.75;
  const width = 0.7;
  for (const side of [-1, 1]) {
    const rail = named(roundedBox(length, 0.12, 0.05, PALETTE.steel, { radius: 0.015, kind: 'metal' }), 'Side rail');
    rail.position.set(length / 2, height - 0.02, side * (width / 2));
    const guard = named(roundedBox(length, 0.04, 0.03, PALETTE.yellow, { radius: 0.01, kind: 'paint' }), 'Guide rail');
    guard.position.set(length / 2, height + 0.12, side * (width / 2 - 0.01));
    group.add(rail, guard);
  }
  const legPlaces = [];
  for (let x = 0.2; x < length; x += 1.6) for (const side of [-1, 1]) legPlaces.push({ position: [x, height / 2, side * (width / 2 - 0.05)] });
  const legs = instanced(boxGeometry(0.06, height, 0.06), material(PALETTE.steel, { kind: 'metal' }), legPlaces);
  legs.name = 'Conveyor legs';
  const rollerPlaces = [];
  for (let x = 0.08; x < length - 0.04; x += 0.16) rollerPlaces.push({ position: [x, height + 0.01, 0], rotation: [Math.PI / 2, 0, 0] });
  const rollers = instanced(roundGeometry('roller', () => new THREE.CylinderGeometry(0.035, 0.035, width - 0.08, 12)), material(0xc9cfdc, { kind: 'metal' }), rollerPlaces, { shadows: false });
  rollers.name = 'Rollers';
  const motor = named(roundedBox(0.35, 0.3, 0.3, PALETTE.accent, { radius: 0.03, kind: 'paint' }), 'Drive motor');
  motor.position.set(length - 0.3, height - 0.3, width / 2 + 0.18);
  const chute = named(roundedBox(0.5, 1.6, 1.0, PALETTE.wallTrim, { radius: 0.03, kind: 'matte' }), 'Outfeed chute');
  chute.position.set(length + 0.2, 0.8, 0);
  group.add(legs, rollers, motor, chute);

  const maxBoxes = 40;
  const boxes = instanced(roundGeometry('carton', () => new THREE.BoxGeometry(0.42, 0.3, 0.36)), material(PALETTE.cardboard, { kind: 'matte' }),
    Array.from({ length: maxBoxes }, () => ({ position: [0, -5, 0] })));
  boxes.name = 'Cartons';
  const tape = instanced(boxGeometry(0.06, 0.006, 0.362), material(PALETTE.tape, { kind: 'matte' }), Array.from({ length: maxBoxes }, () => ({ position: [0, -5, 0] })), { shadows: false });
  tape.name = 'Carton tape';
  group.add(boxes, tape);
  const m = new THREE.Matrix4();
  return {
    group,
    rollers,
    update(positions) {
      const count = Math.min(maxBoxes, positions.length);
      for (let i = 0; i < count; i += 1) {
        const x = Math.min(positions[i], length - 0.2);
        boxes.setMatrixAt(i, m.makeTranslation(x, height + 0.2, 0));
        tape.setMatrixAt(i, m.makeTranslation(x, height + 0.353, 0));
      }
      boxes.count = count;
      tape.count = count;
      boxes.instanceMatrix.needsUpdate = true;
      tape.instanceMatrix.needsUpdate = true;
      boxes.boundingSphere = null;
      boxes.boundingBox = null;
    },
  };
}
