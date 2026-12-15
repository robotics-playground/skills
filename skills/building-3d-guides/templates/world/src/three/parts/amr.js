// Tote-carrying AMR (autonomous mobile robot), built in code. Forward is local +X, the floor is y = 0. Units: m.
// Sizes are estimates for a small tote AMR (about 0.95 x 0.66 m, 0.35 m tall) // (estimate)
import * as THREE from 'three';
import { cachedGeometry, cylinder, decal, roundedBox, textTexture } from '@core/geometry.js';
import { material } from '@core/materials.js';
import { cssHex, PALETTE } from '../palette.js';

const named = (object, name) => {
  object.name = name;
  return object;
};

/** Plastic tote with handle slots, 0.6 x 0.3 x 0.4 m, base on y = 0. Long side along X. */
export function tote(color = PALETTE.totes[0]) {
  const group = named(new THREE.Group(), 'Tote');
  const body = named(roundedBox(0.6, 0.28, 0.4, color, { radius: 0.025, kind: 'plastic' }), 'Tote body');
  body.position.y = 0.14;
  const inside = named(roundedBox(0.54, 0.02, 0.34, 0x22304d, { radius: 0.008, kind: 'matte' }), 'Tote opening');
  inside.position.y = 0.275;
  group.add(body, inside);
  for (const side of [-1, 1]) {
    const handle = named(roundedBox(0.012, 0.04, 0.14, 0x22304d, { radius: 0.005, kind: 'matte' }), 'Tote handle slot');
    handle.position.set(side * 0.301, 0.22, 0);
    group.add(handle);
  }
  return group;
}

function logoTexture() {
  return textTexture((context, width, height) => {
    context.fillStyle = '#ffffff';
    context.beginPath();
    context.roundRect(4, 4, height - 8, height - 8, 10);
    context.fill();
    context.fillStyle = cssHex(PALETTE.accent);
    context.beginPath();
    context.moveTo(18, height / 2);
    context.lineTo(height / 2, 16);
    context.lineTo(height - 18, height / 2);
    context.lineTo(height / 2, height - 16);
    context.closePath();
    context.fill();
    context.fillStyle = '#ffffff';
    context.font = '700 30px Inter, sans-serif';
    context.textBaseline = 'middle';
    context.fillText('FLEET FLOOR', height + 6, height / 2 + 1);
  }, 320, 64);
}

const logos = new Map(); // one logo texture per accent colour (themes)

function idTexture(id) {
  return textTexture((context, width, height) => {
    context.fillStyle = '#ffffff';
    context.font = '800 54px Inter, sans-serif';
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.fillText(id, width / 2, height / 2 + 3);
  }, 192, 72);
}

/** Decal on a side face: `decal` lies on +Y, so turn it to face +Z or -Z. */
function sideDecal(texture, width, height, side) {
  const plane = decal(texture, width, height);
  plane.rotation.set(0, side > 0 ? 0 : Math.PI, 0);
  return plane;
}

/**
 * AMR with 25+ named sub-parts. Returns { group, ring, lidarHead, deck, tote, wheels }:
 * the scene moves `deck` (lift), spins `lidarHead` and the wheels, colours `ring` by status, shows `tote`.
 */
export function buildAmr(id) {
  const group = new THREE.Group();
  group.name = id;

  // Chassis: bevelled white shell on a dark skirt.
  const skirt = named(roundedBox(0.9, 0.08, 0.6, PALETTE.dark, { radius: 0.03, kind: 'matte' }), 'Skirt');
  skirt.position.y = 0.1;
  const chassis = named(roundedBox(0.95, 0.2, 0.66, PALETTE.white, { radius: 0.06, segments: 3, kind: 'plastic' }), 'Chassis');
  chassis.position.y = 0.21;
  group.add(skirt, chassis);

  // Side panels (accent) with logo and the robot number.
  for (const side of [-1, 1]) {
    const panel = named(roundedBox(0.66, 0.11, 0.02, PALETTE.accent, { radius: 0.008, kind: 'paint' }), side > 0 ? 'Side panel R' : 'Side panel L');
    panel.position.set(-0.04, 0.2, side * 0.331);
    group.add(panel);
    const face = side > 0 ? sideDecal(idTexture(id), 0.26, 0.095, 1) : sideDecal(logos.get(PALETTE.accent) ?? logos.set(PALETTE.accent, logoTexture()).get(PALETTE.accent), 0.5, 0.1, -1);
    face.name = side > 0 ? 'ID number decal' : 'Logo decal';
    face.position.set(side > 0 ? 0.12 : -0.04, 0.2, side * 0.3425);
    group.add(face);
    // Seam line between upper shell and lower body.
    const seam = named(new THREE.Mesh(cachedGeometry('amr-seam', () => new THREE.BoxGeometry(0.86, 0.006, 0.004)), material(0xc3c9da, { kind: 'matte' })), 'Panel seam');
    seam.position.set(0, 0.285, side * 0.331);
    group.add(seam);
  }

  // Bumpers (rubber).
  for (const [x, name] of [[0.49, 'Front bumper'], [-0.49, 'Rear bumper']]) {
    const bumper = named(roundedBox(0.05, 0.1, 0.6, PALETTE.rubber, { radius: 0.02, kind: 'rubber' }), name);
    bumper.position.set(x, 0.14, 0);
    group.add(bumper);
  }

  // Front sensors: depth camera window and two headlights.
  const camera = named(roundedBox(0.03, 0.045, 0.16, 0x10151f, { radius: 0.01, kind: 'plastic' }), 'Depth camera');
  camera.position.set(0.47, 0.26, 0);
  group.add(camera);
  for (const side of [-1, 1]) {
    const light = named(new THREE.Mesh(cachedGeometry('amr-headlight', () => new THREE.CircleGeometry(0.018, 16)), new THREE.MeshBasicMaterial({ color: 0xfdfcf3 })), 'Headlight');
    light.rotation.y = Math.PI / 2;
    light.position.set(0.476, 0.26, side * 0.2);
    group.add(light);
  }

  // Status light ring along the top edge (colour = status).
  const ringMaterial = new THREE.MeshBasicMaterial({ color: PALETTE.grey });
  const ring = named(new THREE.Mesh(cachedGeometry('amr-ring', () => {
    const outline = (path, w, d, r) => {
      path.moveTo(-w / 2 + r, -d / 2);
      path.lineTo(w / 2 - r, -d / 2);
      path.quadraticCurveTo(w / 2, -d / 2, w / 2, -d / 2 + r);
      path.lineTo(w / 2, d / 2 - r);
      path.quadraticCurveTo(w / 2, d / 2, w / 2 - r, d / 2);
      path.lineTo(-w / 2 + r, d / 2);
      path.quadraticCurveTo(-w / 2, d / 2, -w / 2, d / 2 - r);
      path.lineTo(-w / 2, -d / 2 + r);
      path.quadraticCurveTo(-w / 2, -d / 2, -w / 2 + r, -d / 2);
      return path;
    };
    const shape = outline(new THREE.Shape(), 0.93, 0.64, 0.07);
    shape.holes.push(outline(new THREE.Path(), 0.86, 0.57, 0.05));
    const geometry = new THREE.ExtrudeGeometry(shape, { depth: 0.014, bevelEnabled: false, curveSegments: 4 });
    geometry.rotateX(Math.PI / 2);
    return geometry;
  }), ringMaterial), 'Status light ring');
  ring.position.y = 0.318;
  group.add(ring);

  // Lift: column + deck plate with rubber pads; the deck rises when a tote is on board.
  const deck = named(new THREE.Group(), 'Lift deck');
  const plate = named(roundedBox(0.62, 0.03, 0.5, 0xd5dae8, { radius: 0.012, kind: 'metal' }), 'Deck plate');
  plate.position.y = 0.015;
  deck.add(plate);
  for (const [x, z] of [[-0.24, -0.18], [-0.24, 0.18], [0.2, -0.18], [0.2, 0.18]]) {
    const pad = named(cylinder(0.025, 0.025, 0.01, PALETTE.rubber, 12, { kind: 'rubber' }), 'Deck pad');
    pad.position.set(x, 0.035, z);
    deck.add(pad);
  }
  const deckTote = tote(PALETTE.totes[0]);
  deckTote.position.y = 0.04;
  deckTote.visible = false;
  deck.add(deckTote);
  deck.position.set(-0.07, 0.315, 0);
  const column = named(cylinder(0.07, 0.08, 0.12, PALETTE.metal, 20, { kind: 'metal' }), 'Lift column');
  column.position.set(-0.07, 0.28, 0);
  group.add(column, deck);

  // Lidar puck at the front of the top.
  const lidarBase = named(cylinder(0.06, 0.065, 0.03, PALETTE.dark, 24, { kind: 'matte' }), 'Lidar base');
  lidarBase.position.set(0.36, 0.335, 0);
  const lidarHead = named(new THREE.Group(), 'Lidar head');
  const head = named(cylinder(0.052, 0.055, 0.05, 0x1a1f2b, 24, { kind: 'plastic' }), 'Lidar housing');
  const lens = named(cylinder(0.0535, 0.0535, 0.016, 0x5fd0ff, 24, { kind: 'plastic' }), 'Lidar window');
  lens.position.y = 0.002;
  const notch = named(roundedBox(0.02, 0.012, 0.03, 0xffffff, { radius: 0.004 }), 'Lidar index mark');
  notch.position.set(0.05, 0.02, 0);
  lidarHead.add(head, lens, notch);
  lidarHead.position.set(0.36, 0.375, 0);
  group.add(lidarBase, lidarHead);

  // E-stop (yellow collar, red mushroom) at the rear corner; antenna next to it.
  const collar = named(cylinder(0.038, 0.04, 0.02, PALETTE.yellow, 20, { kind: 'plastic' }), 'E-stop collar');
  collar.position.set(-0.38, 0.32, 0.22);
  const button = named(cylinder(0.026, 0.03, 0.022, PALETTE.red, 20, { kind: 'plastic' }), 'E-stop button');
  button.position.set(-0.38, 0.34, 0.22);
  const antenna = named(cylinder(0.006, 0.008, 0.12, PALETTE.dark, 8, { kind: 'rubber' }), 'Wi-Fi antenna');
  antenna.position.set(-0.4, 0.37, -0.24);
  group.add(collar, button, antenna);

  // Drive wheels with hubs, and four casters.
  const wheels = [];
  for (const side of [-1, 1]) {
    const wheel = named(new THREE.Group(), side > 0 ? 'Drive wheel R' : 'Drive wheel L');
    const tyre = named(cylinder(0.075, 0.075, 0.045, PALETTE.rubber, 24, { kind: 'rubber' }), 'Tyre');
    const hub = named(cylinder(0.04, 0.04, 0.05, PALETTE.metal, 16, { kind: 'metal' }), 'Wheel hub');
    const spoke = named(roundedBox(0.06, 0.052, 0.012, PALETTE.dark, { radius: 0.004 }), 'Hub spoke');
    wheel.add(tyre, hub, spoke);
    wheel.rotation.x = Math.PI / 2;
    wheel.position.set(0, 0.075, side * 0.3);
    wheels.push(wheel);
    group.add(wheel);
  }
  for (const [x, z] of [[0.34, -0.22], [0.34, 0.22], [-0.34, -0.22], [-0.34, 0.22]]) {
    const caster = named(new THREE.Group(), 'Caster');
    const fork = named(roundedBox(0.04, 0.04, 0.03, PALETTE.metal, { radius: 0.006, kind: 'metal' }), 'Caster fork');
    fork.position.y = 0.05;
    const roller = named(cylinder(0.025, 0.025, 0.02, PALETTE.rubber, 12, { kind: 'rubber' }), 'Caster wheel');
    roller.rotation.x = Math.PI / 2;
    roller.position.y = 0.025;
    caster.add(fork, roller);
    caster.position.set(x, 0, z);
    group.add(caster);
  }

  // Charging contacts under the front bumper (they meet the charger plates).
  for (const side of [-1, 1]) {
    const contact = named(roundedBox(0.03, 0.03, 0.08, PALETTE.copper, { radius: 0.006, kind: 'gold' }), 'Charging contact');
    contact.position.set(0.5, 0.06, side * 0.12);
    group.add(contact);
  }

  return { group, ring, ringMaterial, lidarHead, deck, tote: deckTote, wheels };
}
