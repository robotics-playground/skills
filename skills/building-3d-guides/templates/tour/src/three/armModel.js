import * as THREE from 'three';
import { box, cylinder, lathe, mesh, roundedBox, sphere } from '@core/geometry.js';
import { hexNut, panScrew, standoff } from '@core/hardware.js';
import { material, physical } from '@core/materials.js';
import { GRIPPER, LENGTHS, PARTS, SERVOS } from '../data/product.js';
import { applyPose, createPivots } from './frames.js';
import {
  aluminium, anodisedOrange, cableClip, COLORS, drawText, faceLabel, housingWalls, lidPlate, linkPlate, named,
  orient, ribbon, servo, spurGear, updateRibbon, uprightPlate,
} from './parts.js';

// The ARM-4 model, built in stages (the loader times each stage). Three.js frame, mm.
// Base and bearing are static; everything above the turntable hangs on the pivot chain from frames.js.
// Heights (decided): feet 0-4, housing 4-36, lid 36-40.8, riser 40.8-47, bearing 47-53, turntable 53.5-57.5.

const T0 = 57.5; // turntable top
const at = (object, x, y, z) => { object.position.set(x, y, z); return object; };
const screwOf = (ref, size, length) => {
  const screw = panScrew(PARTS[ref].name, { size, length });
  screw.userData.ref = ref;
  return screw;
};

/** Shared build context: root, pivots, explode list, label anchors, section targets, cable updaters. */
export function createArmContext() {
  const root = new THREE.Group();
  root.name = 'ARM-4';
  const pivots = createPivots(LENGTHS);
  const base = new THREE.Group();
  base.name = 'base';
  root.add(base, pivots.yaw);
  return { root, pivots, base, explodes: [], anchors: [], section: [], cables: [], leds: [], gears: [], fingers: [], parts: {} };
}

const explode = (context, object, vector) => context.explodes.push([object, vector]);
const anchor = (context, text, object, offset = [0, 0, 0]) => context.anchors.push({ text, object, offset: new THREE.Vector3(...offset) });

/** Stage 1: base housing, feet, lid screws, ballast, controller PCB, ports, ID plate, LED ring. */
export function buildBase(context) {
  const { base } = context;
  const graphite = material(COLORS.graphite, { kind: 'plastic' });

  const housing = named('base');
  const { walls, rounded } = housingWalls(150, 150, 3, 32, 10, graphite);
  walls.position.y = 4;
  const floor = roundedBox(146, 3, 146, material(0x23262c, { kind: 'plastic' }), { radius: 1 });
  floor.position.y = 5.5;
  const lid = lidPlate(150, 150, 4, 10, 37, graphite, rounded);
  lid.position.y = 36;
  const riser = lathe('riser', [[36, 0], [50, 0], [50, 5.4], [49.4, 6.2], [36, 6.2]], graphite, { segments: 48 });
  riser.position.y = 40.8;
  housing.add(walls, floor, lid, riser);
  // Vent slots on both sides (z faces)
  for (const side of [-1, 1]) {
    for (let index = 0; index < 7; index += 1) {
      const vent = box(3, 14, 0.8, 0x111317, { edges: false });
      at(vent, -30 + index * 10, 21, side * 75.25);
      housing.add(vent);
    }
  }
  base.add(housing);
  context.parts.housing = housing;
  context.section.push(housing);

  const feet = named('feet');
  for (const x of [-60, 60]) for (const z of [-60, 60]) feet.add(at(cylinder(7, 7, 4, material(COLORS.rubber, { kind: 'rubber' }), 24), x, 2, z));
  base.add(feet);
  explode(context, feet, [0, -14, 0]);

  const screws = named('baseScrews');
  for (const x of [-64, 64]) for (const z of [-64, 64]) screws.add(at(panScrew(PARTS.baseScrews.name, { size: 'M3', length: 8 }), x, 40.8, z));
  base.add(screws);
  explode(context, screws, [0, 40, 0]);

  // Ballast plate with a pocket for the yaw servo (inside)
  const weight = named('weight', { role: 'inner' });
  const plateShape = new THREE.Shape();
  plateShape.moveTo(-65, -65); plateShape.lineTo(65, -65); plateShape.lineTo(65, 65); plateShape.lineTo(-65, 65); plateShape.lineTo(-65, -65);
  const pocket = new THREE.Path();
  pocket.moveTo(-14, -13); pocket.lineTo(34, -13); pocket.lineTo(34, 13); pocket.lineTo(-14, 13); pocket.lineTo(-14, -13);
  plateShape.holes.push(pocket);
  const ballast = mesh(new THREE.ExtrudeGeometry(plateShape, { depth: 6, bevelEnabled: true, bevelSize: 0.5, bevelThickness: 0.5, bevelSegments: 1 }),
    physical('metal', 0x70757d, { roughness: 0.55, metalness: 0.7 }));
  ballast.rotation.x = -Math.PI / 2;
  ballast.position.y = 7.5;
  weight.add(ballast);
  base.add(weight);
  context.section.push(weight);

  // Controller PCB on brass standoffs, behind the yaw servo
  const pcb = named('pcb', { role: 'inner' });
  const board = roundedBox(56, 1.6, 110, material(COLORS.pcb, { kind: 'pcb' }), { radius: 0.4 });
  board.position.y = 17.8;
  pcb.add(board);
  for (const x of [-24, 24]) for (const z of [-50, 50]) pcb.add(at(standoff('M3 standoff 4 mm', { size: 'M3', length: 4 }), x, 17, z));
  const shield = roundedBox(18, 3.2, 25.5, physical('metal', 0xd4d6d9, { roughness: 0.3 }), { radius: 0.3 });
  pcb.add(at(shield, 6, 20.2, -30));
  const antenna = box(18, 0.8, 6, material(0x1a1a1a, { kind: 'pcb' }));
  pcb.add(at(antenna, 6, 19, -46));
  const driver = box(8, 1.4, 10, material(0x15161a, { kind: 'plastic' }));
  pcb.add(at(driver, -8, 19.3, 8));
  for (const z of [22, 34]) {
    const capacitor = cylinder(4, 4, 9, material(0x1b2f5c, { kind: 'plastic' }), 20);
    pcb.add(at(capacitor, 12, 23.1, z));
  }
  const terminal = roundedBox(8, 9, 10, material(0x2a6bd1, { kind: 'plastic' }), { radius: 0.6 });
  pcb.add(at(terminal, -20, 23.1, 30));
  // Servo header strip: 3 rows x 8 pins (instanced pins)
  const strip = box(7.6, 2.5, 20.3, material(0x111111, { kind: 'plastic' }));
  pcb.add(at(strip, 14, 19.9, -2));
  const pins = new THREE.InstancedMesh(new THREE.BoxGeometry(0.64, 6, 0.64), physical('gold', 0xd8b04a), 24);
  const matrix = new THREE.Matrix4();
  for (let row = 0; row < 3; row += 1) for (let column = 0; column < 8; column += 1) {
    matrix.makeTranslation(11.46 + row * 2.54, 22, -10.9 + column * 2.54);
    pins.setMatrixAt(row * 8 + column, matrix);
  }
  pins.userData.noEdges = true;
  pcb.add(pins);
  base.add(pcb);
  context.section.push(pcb);

  // Rear panel: DC jack, USB-C, power switch, silk labels
  const jack = named('jack');
  const barrel = cylinder(4.5, 4.5, 6, physical('metal', 0xbfc3c8, { roughness: 0.3 }), 24);
  barrel.rotation.z = Math.PI / 2;
  jack.add(at(barrel, -76, 18, 34));
  const bore = cylinder(2.8, 2.8, 6.2, 0x15161a, 20, { edges: false });
  bore.rotation.z = Math.PI / 2;
  jack.add(at(bore, -76.2, 18, 34));
  const jackNut = hexNut('Jack nut', { size: 'M3' });
  jackNut.scale.setScalar(2.2);
  jackNut.rotation.z = Math.PI / 2;
  jack.add(at(jackNut, -75.2, 18, 34));
  base.add(jack);

  const usb = named('usb');
  const receptacle = roundedBox(2.4, 3.4, 9.2, physical('metal', 0xc7cbd0, { roughness: 0.25 }), { radius: 1.2 });
  usb.add(at(receptacle, -75.4, 18, 2));
  const tongue = box(2.6, 1.4, 6.6, 0x111111, { edges: false });
  usb.add(at(tongue, -75.5, 18, 2));
  base.add(usb);

  const powerSwitch = named('switch');
  const bezel = roundedBox(3, 11, 15, material(0x16171b, { kind: 'plastic' }), { radius: 0.8 });
  const rocker = roundedBox(2.4, 9, 6.5, material(0x26282d, { kind: 'plastic' }), { radius: 0.8 });
  rocker.rotation.z = 0.18;
  powerSwitch.add(at(bezel, -76, 19, -32), at(rocker, -77.3, 19, -33.5));
  base.add(powerSwitch);
  context.parts.powerSwitch = powerSwitch;

  const rearLabel = faceLabel((ctx, w, h) => {
    drawText(ctx, 'PWR', w * 0.1, h * 0.5, h * 0.42, { color: '#d9d4c5' });
    drawText(ctx, 'USB-C', w * 0.46, h * 0.5, h * 0.42, { color: '#d9d4c5' });
    drawText(ctx, '6V ⎓ 5A', w * 0.74, h * 0.5, h * 0.42, { color: '#d9d4c5' });
  }, 90, 6);
  rearLabel.rotation.y = -Math.PI / 2;
  base.add(at(rearLabel, -75.1, 29, 0));

  // ID plate on the front face
  const idPlate = named('logo', { role: 'keep' });
  const plate = faceLabel((ctx, w, h) => {
    ctx.fillStyle = '#c9ccd1';
    ctx.fillRect(0, 0, w, h);
    ctx.fillStyle = '#e2662a';
    ctx.fillRect(0, 0, w * 0.035, h);
    drawText(ctx, 'ARM-4', w * 0.08, h * 0.38, h * 0.42, { color: '#1d2433' });
    drawText(ctx, 'DESK MANIPULATOR · SN 0417 · 6 V', w * 0.08, h * 0.76, h * 0.17, { color: '#1d2433', weight: 400 });
    ctx.strokeStyle = '#8b9096';
    ctx.lineWidth = 3;
    ctx.strokeRect(1.5, 1.5, w - 3, h - 3);
  }, 66, 17);
  plate.rotation.y = Math.PI / 2;
  idPlate.add(at(plate, 75.1, 22, 0));
  base.add(idPlate);
  context.parts.idPlate = idPlate;

  // Status LED ring: ring PCB, 24 LEDs (own materials, coloured at run time), acrylic diffuser
  const ledRing = named('ledRing');
  const ringBoard = lathe('led-board', [[54, 0], [64, 0], [64, 1.6], [54, 1.6]], material(0x101114, { kind: 'pcb' }), { segments: 64 });
  ringBoard.position.y = 40.8;
  ledRing.add(ringBoard);
  for (let index = 0; index < 24; index += 1) {
    const angle = (index / 24) * Math.PI * 2;
    const led = box(5, 1.6, 5, new THREE.MeshBasicMaterial({ color: 0x3a2a20, toneMapped: false }), { edges: false });
    led.material.userData.outlineParameters = { visible: false };
    led.userData.renderRole = 'keep';
    led.position.set(Math.cos(angle) * 59, 43.2, Math.sin(angle) * 59);
    led.rotation.y = -angle;
    ledRing.add(led);
    context.leds.push(led);
  }
  const diffuser = lathe('led-diffuser', [[53.5, 0], [64.5, 0], [64.5, 2.4], [63.6, 3], [54.4, 3], [53.5, 2.4]], material(0xf4efe4, { kind: 'acrylic' }), { segments: 64 });
  diffuser.position.y = 42.4;
  ledRing.add(diffuser);
  base.add(ledRing);
  explode(context, ledRing, [0, 22, 0]);
  context.section.push(ledRing);
}

/** Stage 2: turntable bearing, yaw servo, turntable plate. */
export function buildTurntable(context) {
  const { base, pivots } = context;
  const bearing = named('bearing');
  const outer = lathe('bearing-outer', [[43, 0], [50, 0], [50, 6], [43, 6], [43, 3.6], [44.5, 3], [43, 2.4]], aluminium(), { segments: 64 });
  const inner = lathe('bearing-inner', [[36, 0], [41, 0], [41, 2.4], [39.5, 3], [41, 3.6], [41, 6], [36, 6]], aluminium(), { segments: 64 });
  outer.position.y = 47;
  inner.position.y = 47;
  bearing.add(outer, inner);
  const balls = new THREE.Group();
  balls.userData.renderRole = 'inner';
  for (let index = 0; index < 18; index += 1) {
    const angle = (index / 18) * Math.PI * 2;
    balls.add(at(sphere(1.9, physical('metal', 0xe6e8eb, { roughness: 0.15 })), Math.cos(angle) * 42, 50, Math.sin(angle) * 42));
  }
  bearing.add(balls);
  base.add(bearing);
  explode(context, bearing, [0, 34, 0]);
  context.section.push(bearing);

  const yawServo = servo(SERVOS.DS3218MG, 'yawServo');
  yawServo.group.position.y = 47; // case top just under the bearing bore, case bottom on the floor
  base.add(yawServo.group);
  context.parts.yawServo = yawServo;
  context.section.push(yawServo.group);
  anchor(context, 'J1 BASE YAW · DS3218MG', yawServo.group, [10, -8, 0]);

  pivots.yaw.add(at(yawServo.horn, 0, 47, 0));
  const turntable = named('turntable');
  const disc = lathe('turntable', [[0, 0], [47, 0], [48, 0.6], [48, 3.4], [47.2, 4], [0, 4]], anodisedOrange(), { segments: 64 });
  disc.position.y = T0 - 4;
  turntable.add(disc);
  for (let index = 0; index < 6; index += 1) {
    const angle = (index / 6) * Math.PI * 2 + Math.PI / 6;
    turntable.add(at(screwOf('armScrews', 'M3', 6), Math.cos(angle) * 41, T0, Math.sin(angle) * 41));
  }
  pivots.yaw.add(turntable);
  explode(context, turntable, [0, 50, 0]);
  context.section.push(turntable);
}

/** Stage 3: shoulder U-bracket and J2 servo (turn with the yaw). */
export function buildShoulder(context) {
  const { pivots } = context;
  const { h0 } = LENGTHS;
  const bracket = named('shoulderBracket');
  const foot = roundedBox(56, 2, 64, aluminium(), { radius: 0.6 });
  foot.position.y = T0 + 1;
  bracket.add(foot);
  const height = h0 - (T0 + 2) + 22;
  for (const side of [-1, 1]) {
    const upright = uprightPlate('shoulder', 44, height, 2, 14);
    at(upright, 0, T0 + 2, side * 27);
    bracket.add(upright);
    const bend = box(44, 2, 6, aluminium());
    bracket.add(at(bend, 0, T0 + 3, side * 24));
  }
  for (const x of [-20, 20]) for (const z of [-22, 22]) bracket.add(at(screwOf('armScrews', 'M3', 6), x, T0 + 2, z));
  // Idler: flanged bearing on the -z upright
  const flange = cylinder(7, 7, 3, physical('metal', 0xd9dce0, { roughness: 0.2 }), 28);
  flange.rotation.x = Math.PI / 2;
  bracket.add(at(flange, 0, h0, -29.5));
  pivots.yaw.add(bracket);
  explode(context, bracket, [0, 26, 0]);

  const shoulderServo = servo(SERVOS.DS3218MG, 'shoulderServo');
  orient(shoulderServo.group, [0, -1, 0], [0, 0, 1]);
  shoulderServo.group.position.set(0, h0, 20);
  pivots.yaw.add(shoulderServo.group);
  context.parts.shoulderServo = shoulderServo;
  explode(context, shoulderServo.group, [0, 0, 75]);
  anchor(context, 'J2 SHOULDER · DS3218MG', shoulderServo.group, [0, -20, 0]);

  orient(shoulderServo.horn, [1, 0, 0], [0, 0, 1]);
  pivots.shoulder.add(at(shoulderServo.horn, 0, 0, 20));
  explode(context, shoulderServo.horn, [0, 0, 40]);
}

/** Stage 4: upper arm plates, spacers, hub, J3 elbow servo. */
export function buildUpperArm(context) {
  const { pivots } = context;
  const { l1 } = LENGTHS;
  const link = named('upperArm');
  const plates = [];
  for (const side of [-1, 1]) {
    const plate = linkPlate('upper', l1, 16, 2, { slots: 2 });
    at(plate, 0, 0, side * 31);
    link.add(plate);
    plates.push(plate);
    explode(context, plate, [0, 0, side * 28]);
  }
  const hub = cylinder(9, 9, 3.5, aluminium(), 32);
  hub.rotation.x = Math.PI / 2;
  link.add(at(hub, 0, 0, 28.25));
  const boltHead = cylinder(4.2, 4.2, 3, physical('metal', 0x9ea3aa, { roughness: 0.3 }), 6);
  boltHead.rotation.x = Math.PI / 2;
  link.add(at(boltHead, 0, 0, -33.5));
  for (const x of [38, 66]) {
    const spacer = cylinder(3, 3, 60, aluminium(), 16);
    spacer.rotation.x = Math.PI / 2;
    link.add(at(spacer, x, 6, 0));
    for (const side of [-1, 1]) {
      const screw = screwOf('armScrews', 'M3', 6);
      screw.rotation.x = side * Math.PI / 2;
      link.add(at(screw, x, 6, side * 32));
    }
  }
  pivots.shoulder.add(link);
  context.parts.upperArm = link;

  const elbowServo = servo(SERVOS.MG996R, 'elbowServo');
  orient(elbowServo.group, [-1, 0, 0], [0, 0, 1]);
  elbowServo.group.position.set(l1, 0, 20);
  pivots.shoulder.add(elbowServo.group);
  context.parts.elbowServo = elbowServo;
  explode(context, elbowServo.group, [0, 0, 70]);
  anchor(context, 'J3 ELBOW · MG996R', elbowServo.group, [-18, 14, 0]);

  orient(elbowServo.horn, [1, 0, 0], [0, 0, 1]);
  pivots.elbow.add(at(elbowServo.horn, 0, 0, 20));
  explode(context, elbowServo.horn, [0, 0, 36]);

  const clips = named('cableClips');
  for (const x of [26, 52, 96]) clips.add(at(cableClip(), x, -10, -27.5));
  pivots.shoulder.add(clips);
}

/** Stage 5: forearm channel, J4 wrist servo. */
export function buildForearm(context) {
  const { pivots } = context;
  const { l2 } = LENGTHS;
  const link = named('forearm');
  for (const side of [-1, 1]) {
    const plate = linkPlate('fore', l2, 13, 2, { slots: 2 });
    at(plate, 0, 0, side * 28);
    link.add(plate);
    explode(context, plate, [0, 0, side * 22]);
  }
  const web = roundedBox(64, 2, 54, aluminium(), { radius: 0.5 });
  link.add(at(web, 58, 12, 0));
  for (const x of [34, 82]) for (const z of [-20, 20]) link.add(at(screwOf('armScrews', 'M2_5', 5), x, 13, z));
  const washer = cylinder(5, 5, 2, physical('metal', 0xb9bec6, { roughness: 0.3 }), 24);
  washer.rotation.x = Math.PI / 2;
  link.add(at(washer, 0, 0, -30));
  pivots.elbow.add(link);
  context.parts.forearm = link;

  const wristServo = servo(SERVOS.MG90S, 'wristServo');
  orient(wristServo.group, [-1, 0, 0], [0, 0, 1]);
  wristServo.group.position.set(l2, 0, 12);
  pivots.elbow.add(wristServo.group);
  context.parts.wristServo = wristServo;
  explode(context, wristServo.group, [0, 0, 52]);
  anchor(context, 'J4 WRIST · MG90S', wristServo.group, [-8, 10, 0]);

  orient(wristServo.horn, [1, 0, 0], [0, 0, 1]);
  pivots.wrist.add(at(wristServo.horn, 0, 0, 12));

  const clips = named('cableClips', { suffix: ' ' });
  for (const x of [30, 78]) clips.add(at(cableClip(), x, -8, -24.5));
  pivots.elbow.add(clips);
}

/** Stage 6: wrist bracket, gripper servo, gear pair, fingers with pads, wrist camera. */
export function buildWrist(context) {
  const { pivots } = context;
  const bracket = named('wristBracket');
  for (const side of [-1, 1]) {
    const plate = linkPlate('wrist', 24, 10, 1.5, { slots: 0 });
    at(plate, 0, 0, side * 20);
    bracket.add(plate);
  }
  const spacer = cylinder(5, 5, 2, aluminium(), 20);
  spacer.rotation.x = Math.PI / 2;
  bracket.add(at(spacer, 0, 0, 19));
  const gripperBase = roundedBox(3, 40, 44, aluminium(), { radius: 0.6 });
  bracket.add(at(gripperBase, 31.5, 0, 0));
  for (const y of [-15, 15]) for (const z of [-17, 17]) {
    const screw = screwOf('armScrews', 'M2', 4);
    screw.rotation.z = -Math.PI / 2;
    bracket.add(at(screw, 33, y, z));
  }
  const rail = roundedBox(6, 4, 54, aluminium(), { radius: 0.5 });
  bracket.add(at(rail, 37, -14, 0));
  pivots.wrist.add(bracket);
  explode(context, bracket, [12, 0, 0]);

  const gripperServo = servo(SERVOS.MG90S, 'gripperServo');
  orient(gripperServo.group, [0, -1, 0], [1, 0, 0]);
  gripperServo.group.position.set(30, 8, 0);
  pivots.wrist.add(gripperServo.group);
  context.parts.gripperServo = gripperServo;
  explode(context, gripperServo.group, [-18, 26, 0]);

  const gears = named('gears');
  const pom = material(0xece8de, { kind: 'plastic' });
  for (const y of [8, -8]) {
    const mount = new THREE.Group();
    mount.rotation.y = Math.PI / 2;
    const gear = spurGear('grip', GRIPPER.gear.teeth, GRIPPER.gear.module, 3, pom);
    mount.add(gear);
    at(mount, 35, y, 0);
    gears.add(mount);
    context.gears.push(gear);
  }
  pivots.wrist.add(gears);
  explode(context, gears, [20, 0, 0]);

  // Fingers: PA12 body, carriage on the rail, rubber pad with ridges on the inner face
  const fingerMaterial = material(COLORS.orange, { kind: 'plastic' });
  const profile = new THREE.Shape();
  profile.moveTo(36, -18); profile.lineTo(48, -18); profile.lineTo(86, -9); profile.lineTo(103, -8);
  profile.quadraticCurveTo(106, -8, 106, -5); profile.lineTo(106, 6); profile.lineTo(86, 8); profile.lineTo(48, 4);
  profile.lineTo(40, 4); profile.lineTo(36, 0); profile.lineTo(36, -18);
  for (const side of [-1, 1]) {
    const finger = named('fingers', { suffix: side > 0 ? ' · R' : ' · L' });
    const body = mesh(new THREE.ExtrudeGeometry(profile, { depth: 5, bevelEnabled: true, bevelSize: 0.5, bevelThickness: 0.5, bevelSegments: 2, curveSegments: 6 }), fingerMaterial);
    body.position.z = side > 0 ? 2 : -7; // pad inner face at the group origin, body behind the pad
    finger.add(body);
    const carriage = roundedBox(10, 8, 9, material(0x2b2e33, { kind: 'plastic' }), { radius: 0.8 });
    finger.add(at(carriage, 40, -14, side * 6));
    const pad = named('pads', { suffix: side > 0 ? ' · R' : ' · L' });
    const padMaterial = material(0x18191b, { kind: 'rubber' });
    const padBody = roundedBox(16, 13, 2, padMaterial, { radius: 0.5 });
    pad.add(at(padBody, 95, 0, side * 1));
    for (const offset of [-4, 0, 4]) pad.add(at(box(1, 12, 0.8, padMaterial, { edges: false }), 95 + offset, 0, -side * 0.2));
    finger.add(pad);
    finger.userData.side = side;
    pivots.wrist.add(finger);
    context.fingers.push(finger);
  }

  // Wrist camera: board on an L-bracket above the gripper base, lens looking along the tool (+x)
  const camera = named('camera', { role: 'inner' });
  const lBracket = roundedBox(14, 1.5, 26, aluminium(), { radius: 0.4 });
  camera.add(at(lBracket, 27, 20.5, 0));
  const board = roundedBox(1.2, 24, 24, material(0x1a1c20, { kind: 'pcb' }), { radius: 0.3 });
  camera.add(at(board, 33.5, 32, 0));
  const lensHolder = roundedBox(4, 9, 9, material(0x111111, { kind: 'plastic' }), { radius: 0.6 });
  camera.add(at(lensHolder, 36, 32, 0));
  const barrel = cylinder(4, 4, 6, material(0x0d0d0e, { kind: 'plastic' }), 24);
  barrel.rotation.z = -Math.PI / 2;
  camera.add(at(barrel, 41, 32, 0));
  const glass = cylinder(2.6, 2.6, 0.6, material(0x4a6fa5, { kind: 'glass' }), 24);
  glass.rotation.z = -Math.PI / 2;
  camera.add(at(glass, 44.2, 32, 0));
  const flex = box(12, 0.4, 8, material(0xc98a2c, { kind: 'plastic' }), { edges: false });
  camera.add(at(flex, 26, 21.5, 0));
  const lens = new THREE.PerspectiveCamera(66, 4 / 3, 2, 3000); // OV2640 66° (listing)
  lens.rotation.y = -Math.PI / 2;
  lens.position.set(45, 32, 0);
  camera.add(lens);
  pivots.wrist.add(camera);
  context.parts.camera = camera;
  context.wristCamera = lens;
  explode(context, camera, [0, 24, 0]);
  anchor(context, 'WRIST CAM · OV2640', camera, [6, 6, 0]);
  anchor(context, 'GRIPPER · 40 MM STROKE', bracket, [70, -20, 0]);
}

/** Stage 7: servo cables (flat brown / red / orange) routed along the links, rebuilt when joints move. */
export function buildCables(context) {
  const { pivots, base, parts } = context;
  const local = (object, point) => {
    object.updateWorldMatrix(true, false);
    return object.localToWorld(point.clone());
  };
  const toYaw = (point) => pivots.yaw.worldToLocal(point.clone());
  const servoExit = (servoParts) => local(servoParts.group, servoParts.cablePoint);
  const inFrame = (frame, x, y, z) => local(frame, new THREE.Vector3(x, y, z));

  // Static: yaw servo to the PCB header (in the base)
  base.updateWorldMatrix(true, true);
  const yawCable = ribbon([
    servoExit(parts.yawServo), new THREE.Vector3(36, 12, -6), new THREE.Vector3(24, 16, -14), new THREE.Vector3(16, 22, -8),
  ], { across: new THREE.Vector3(0, 1, 0) });
  base.add(yawCable);
  context.section.push(yawCable);

  // Dynamic harnesses, expressed in the yaw frame
  const routes = [
    () => [
      servoExit(parts.gripperServo), inFrame(pivots.wrist, 8, -8, -10), inFrame(pivots.wrist, -4, -12, -22),
      inFrame(pivots.elbow, 96, -8, -24.5), inFrame(pivots.elbow, 54, -8, -24.5), inFrame(pivots.elbow, 14, -10, -24.5),
      inFrame(pivots.elbow, -2, -16, -26), inFrame(pivots.shoulder, 104, -12, -27.5), inFrame(pivots.shoulder, 60, -10, -27.5),
      inFrame(pivots.shoulder, 14, -10, -27.5), inFrame(pivots.shoulder, -6, -16, -24), inFrame(pivots.yaw, -6, 74, -18),
      inFrame(pivots.yaw, -4, 62, -8), inFrame(pivots.yaw, 0, 54, 0),
    ],
    () => [
      servoExit(parts.wristServo), inFrame(pivots.elbow, 116, -10, -18), inFrame(pivots.elbow, 100, -8, -23),
      inFrame(pivots.elbow, 54, -8, -23), inFrame(pivots.elbow, 14, -10, -23), inFrame(pivots.elbow, -2, -16, -24.5),
      inFrame(pivots.shoulder, 104, -12, -26), inFrame(pivots.shoulder, 60, -10, -26), inFrame(pivots.shoulder, 14, -10, -26),
      inFrame(pivots.shoulder, -6, -16, -22.5), inFrame(pivots.yaw, -6, 74, -16), inFrame(pivots.yaw, -2, 62, -6), inFrame(pivots.yaw, 2, 54, 0),
    ],
    () => [
      servoExit(parts.elbowServo), inFrame(pivots.shoulder, 128, -6, -16), inFrame(pivots.shoulder, 104, -10, -24.5),
      inFrame(pivots.shoulder, 60, -10, -24.5), inFrame(pivots.shoulder, 14, -10, -24.5), inFrame(pivots.shoulder, -6, -16, -21),
      inFrame(pivots.yaw, -8, 76, -14), inFrame(pivots.yaw, 0, 62, -4), inFrame(pivots.yaw, 4, 54, 0),
    ],
    () => [
      servoExit(parts.shoulderServo), inFrame(pivots.yaw, -2, 76, -8), inFrame(pivots.yaw, 6, 64, -2), inFrame(pivots.yaw, 6, 54, 0),
    ],
  ];
  const harnesses = routes.map((route) => {
    const cable = ribbon(route().map(toYaw));
    pivots.yaw.add(cable);
    return { cable, route };
  });
  context.updateCables = () => {
    pivots.yaw.updateWorldMatrix(true, true);
    for (const { cable, route } of harnesses) updateRibbon(cable, route().map(toYaw));
  };
}

/** Pose the model: joints (degrees), gripper gap (mm), gear turn follows the fingers. */
export function poseArm(context, q, gap) {
  applyPose(context.pivots, q);
  for (const finger of context.fingers) {
    const side = finger.userData.side;
    finger.position.z = side * (gap / 2);
  }
  const turn = ((GRIPPER.stroke - gap) / GRIPPER.stroke) * 1.2;
  context.gears.forEach((gear, index) => { gear.rotation.z = index === 0 ? turn : -turn; });
}

export const ARM_STAGES = [
  ['BASE · HOUSING · BALLAST · PCB · LED RING', buildBase],
  ['TURNTABLE · BEARING ×18 BALLS · J1 SERVO', buildTurntable],
  ['SHOULDER · U-BRACKET · J2 SERVO', buildShoulder],
  ['UPPER ARM · SPACERS · J3 SERVO', buildUpperArm],
  ['FOREARM CHANNEL · J4 SERVO', buildForearm],
  ['WRIST · GRIPPER · GEARS · CAMERA', buildWrist],
  ['SERVO CABLES ×5 · CLIPS', buildCables],
];
