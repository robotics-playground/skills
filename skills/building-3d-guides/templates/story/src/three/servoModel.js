import * as THREE from 'three';
import { box, cylinder, decal, lathe, roundedBox, textTexture } from '@core/geometry.js';
import { panScrew } from '@core/hardware.js';
import { material, physical } from '@core/materials.js';
import { part } from '@core/part.js';
import { wire } from '@core/wires.js';
import { GEARS, LAYOUT, PARTS, SERVO } from '../data/servo.js';
import { axisPositions } from '../sim/gears.js';
import { circlePath, gearShape, plateY, roundedRect, sectorShape } from './shapes.js';

// The hobby servo, built in code to the detail standard: 40 named parts (PARTS in servo.js), real tooth
// counts, fasteners, physical materials, a printed label. Sizes in mm from servo.js; axes as described there.
// buildServo() returns the model plus what the story needs: parts by ref, explode channels, cut targets and
// the spinning groups. It does not need a DOM (labels are skipped without one), so tests can build it.

export const COLORS = {
  case: 0x2a2e35,
  gear: 0xece6d6,
  brass: 0xc9a447,
  steel: 0xc3c8cf,
  copper: 0xc4703c,
  magnet: 0x4a4c52,
  pcb: 0x1b5c3e,
  chip: 0x17181c,
  rubber: 0x1b1b1e,
  endCap: 0x3c3f47,
  brown: 0x6b3f22,
  red: 0xc0262b,
  orange: 0xf08a24,
  carbon: 0x2b2421,
  ceramic: 0xb59f78,
  tin: 0xd9dbe0,
};

const L = SERVO.body.length.value;
const W = SERVO.body.width.value;
const WALL = LAYOUT.wall;
const FW = GEARS.faceWidth;
const M = GEARS.module;
const FLOOR_Y = -30;

const hasDom = () => typeof document !== 'undefined';

/** Canvas text helper. */
function text(context, value, x, y, size, { color = '#fff', weight = 700, align = 'left', font = '"Barlow Semi Condensed", sans-serif' } = {}) {
  context.fillStyle = color;
  context.font = `${weight} ${size}px ${font}`;
  context.textAlign = align;
  context.textBaseline = 'middle';
  context.fillText(value, x, y);
}

/** Flat label facing +z, `width` × `height` mm. Returns null without a DOM. */
function faceLabel(draw, width, height, pixelsPerMm = 20) {
  if (!hasDom()) return null;
  const texture = textTexture(draw, Math.round(width * pixelsPerMm), Math.round(height * pixelsPerMm));
  const surface = new THREE.MeshBasicMaterial({ map: texture, transparent: true, toneMapped: false });
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(width, height), surface);
  plane.raycast = () => {};
  return plane;
}

export function buildServo() {
  const root = new THREE.Group();
  root.name = 'servo';
  const refs = new Map();
  const channels = { lid: [], gears: [], base: [] };
  const cutTargets = [];
  const axes = axisPositions(GEARS, LAYOUT);
  const at = (axis, y = 0) => new THREE.Vector3(axes[axis][0], y, axes[axis][1]);

  /** Named part group for a PARTS entry; several instances get a suffix. */
  const named = (ref, suffix = '') => {
    const entry = PARTS[ref];
    if (!entry) throw new Error(`No PARTS entry "${ref}"`);
    const group = part(`${entry.name}${suffix}`, {}, { ref });
    group.name = `${ref}${suffix.replace(/\s+/g, '')}`;
    if (!refs.has(ref)) refs.set(ref, []);
    refs.get(ref).push(group);
    return group;
  };
  /** Use an existing part group (core hardware) as a named part. */
  const adopt = (ref, group, suffix = '') => {
    group.userData.label = `${PARTS[ref].name}${suffix}`;
    group.userData.ref = ref;
    group.name = `${ref}${suffix.replace(/\s+/g, '')}`;
    if (!refs.has(ref)) refs.set(ref, []);
    refs.get(ref).push(group);
    return group;
  };
  const explode = (channel, object, vector) => channels[channel].push({ object, vector: new THREE.Vector3(...vector) });

  const plastic = material(COLORS.case, { kind: 'plastic' });
  const pom = physical('plastic', COLORS.gear, { roughness: 0.42, clearcoat: 0.15 });
  const brass = material(COLORS.brass, { kind: 'gold' });
  const steel = material(COLORS.steel, { kind: 'metal' });
  const copper = physical('metal', COLORS.copper, { roughness: 0.3, metalness: 0.95 });
  const rubber = material(COLORS.rubber, { kind: 'rubber' });

  // ---- Case ---------------------------------------------------------------------------------------------
  const outerRect = () => roundedRect(L, W, 1.6);
  const innerHole = () => roundedRect(L - 2 * WALL, W - 2 * WALL, 0.6, { hole: true });
  const ring = (key, height) => {
    const shape = outerRect();
    shape.holes.push(innerHole());
    return plateY(`ring:${key}`, shape, height, plastic);
  };
  const bosses = (group, y0, y1) => {
    for (const [x, z] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
      const boss = cylinder(1.7, 1.7, y1 - y0, plastic, 20);
      boss.position.set(x * (L / 2 - 2.6), (y0 + y1) / 2, z * (W / 2 - 2.6));
      group.add(boss);
    }
  };

  const caseMiddle = named('caseMiddle');
  const [m0, m1] = LAYOUT.middle;
  const middleWalls = ring('middle', m1 - m0);
  middleWalls.position.y = m0;
  caseMiddle.add(middleWalls);
  bosses(caseMiddle, m0, m1);
  // Mounting tabs: one plate, case opening and four grommet holes cut out (slightly narrower than the case).
  const tabShape = roundedRect(SERVO.tabs.length.value, W - 0.6, 1.4);
  tabShape.holes.push(roundedRect(L - 2 * WALL, W - 2 * WALL, 0.6, { hole: true }));
  const holeX = SERVO.tabs.holeSpacing.value / 2;
  const holeZ = SERVO.tabs.holeRow.value / 2;
  for (const x of [holeX, -holeX]) for (const z of [holeZ, -holeZ]) tabShape.holes.push(circlePath(x, z, 2.45));
  const tabs = plateY('tabs', tabShape, LAYOUT.tabY[1] - LAYOUT.tabY[0], plastic);
  tabs.position.y = LAYOUT.tabY[0];
  caseMiddle.add(tabs);
  root.add(caseMiddle);
  cutTargets.push(caseMiddle);

  // Grommets and eyelets in the tab holes; the first instance is the front-right one (labels use it).
  const grommetProfile = [[1.5, 0], [3.25, 0], [3.25, 0.9], [2.4, 0.9], [2.4, 3.4], [3.25, 3.4], [3.25, 4.3], [1.5, 4.3], [1.5, 0]];
  const eyeletProfile = [[1.2, -0.3], [2.1, -0.3], [2.1, 0.1], [1.55, 0.1], [1.55, 4.6], [1.2, 4.6], [1.2, -0.3]];
  ['A', 'B', 'C', 'D'].forEach((letter, index) => {
    const x = index < 2 ? holeX : -holeX;
    const z = index % 2 === 0 ? holeZ : -holeZ;
    const grommet = named('grommet', ` ${letter}`);
    grommet.add(lathe('grommet', grommetProfile, rubber, { segments: 28 }));
    grommet.position.set(x, LAYOUT.tabY[0] - 0.9, z);
    const eyelet = named('eyelet', ` ${letter}`);
    eyelet.add(lathe('eyelet', eyeletProfile, brass, { segments: 24 }));
    eyelet.position.set(x, LAYOUT.tabY[0] - 0.9, z);
    root.add(grommet, eyelet);
    cutTargets.push(grommet, eyelet);
  });

  // Label on the front face of the middle case.
  const labelDecal = named('labelDecal');
  const labelPlane = faceLabel((context, w, h) => {
    context.fillStyle = '#e9edf2';
    context.fillRect(0, 0, w, h);
    context.fillStyle = '#13202e';
    context.fillRect(0, 0, w, h * 0.56);
    context.fillStyle = '#5ad1ff';
    context.fillRect(0, h * 0.56, w, h * 0.05);
    text(context, SERVO.name, w * 0.05, h * 0.25, h * 0.28);
    text(context, 'STANDARD', w * 0.95, h * 0.18, h * 0.1, { align: 'right', color: '#9fb3c8', weight: 600 });
    text(context, 'SERVO', w * 0.95, h * 0.3, h * 0.1, { align: 'right', color: '#9fb3c8', weight: 600 });
    text(context, 'ANALOG · 25T SPLINE', w * 0.05, h * 0.46, h * 0.085, { color: '#9fb3c8', weight: 600 });
    text(context, `${SERVO.voltage.value} V`, w * 0.05, h * 0.78, h * 0.12, { color: '#13202e' });
    text(context, `${SERVO.torque.value} kg·cm`, w * 0.38, h * 0.78, h * 0.12, { color: '#13202e' });
    text(context, `${SERVO.speed.value} s/60°`, w * 0.95, h * 0.78, h * 0.12, { color: '#13202e', align: 'right' });
  }, 30, 13.5);
  if (labelPlane) {
    labelPlane.position.set(-1.5, 17.2, W / 2 + 0.03);
    labelDecal.add(labelPlane);
  }
  root.add(labelDecal);
  cutTargets.push(labelDecal);

  // Top case: walls, top plate with the shaft hole, output boss, two stiffening ribs.
  const caseTop = named('caseTop');
  const [t0, t1] = LAYOUT.top;
  const topWalls = ring('top', t1 - 1.2 - (t0 + 0.15));
  topWalls.position.y = t0 + 0.15;
  const plateShape = outerRect();
  plateShape.holes.push(circlePath(axes.O[0], -axes.O[1], 3.2));
  const topPlate = plateY('topPlate', plateShape, 1.2, plastic);
  topPlate.position.y = t1 - 1.2;
  const boss = lathe('boss', [[3.2, 0], [5, 0], [5, LAYOUT.bossTop - t1 - 0.3], [4.7, LAYOUT.bossTop - t1], [3.2, LAYOUT.bossTop - t1], [3.2, 0]], plastic, { segments: 40 });
  boss.position.copy(at('O', t1));
  caseTop.add(topWalls, topPlate, boss);
  for (const z of [-5.5, 5.5]) {
    const rib = roundedBox(16, 0.7, 1.1, plastic, { radius: 0.3 });
    rib.position.set(-9, t1 + 0.35, z);
    caseTop.add(rib);
  }
  bosses(caseTop, t0 + 0.15, t1 - 1.2);
  root.add(caseTop);
  cutTargets.push(caseTop);
  explode('lid', caseTop, [0, 24, 0]);

  const outputBushing = named('outputBushing');
  outputBushing.add(lathe('bushing', [[2.05, 0], [3.15, 0], [3.15, 1.15], [2.05, 1.15], [2.05, 0]], brass, { segments: 32 }));
  outputBushing.position.copy(at('O', LAYOUT.bossTop - 1.0));
  root.add(outputBushing);
  explode('lid', outputBushing, [0, 24, 0]);

  // Bottom cover: floor, walls, bosses; serial sticker underneath.
  const caseBottom = named('caseBottom');
  const [b0, b1] = LAYOUT.bottom;
  const floor = plateY('bottomFloor', outerRect(), 1.2, plastic);
  floor.position.y = b0;
  const bottomWalls = ring('bottom', b1 - 0.15 - (b0 + 1.2));
  bottomWalls.position.y = b0 + 1.2;
  caseBottom.add(floor, bottomWalls);
  bosses(caseBottom, b0 + 1.2, b1 - 0.15);
  root.add(caseBottom);
  cutTargets.push(caseBottom);
  explode('base', caseBottom, [0, -22, 0]);

  const serialSticker = named('serialSticker');
  const sticker = faceLabel((context, w, h) => {
    context.fillStyle = '#d8dde3';
    context.fillRect(0, 0, w, h);
    text(context, 'SN 26-1204-0457', w / 2, h * 0.32, h * 0.26, { color: '#1b232c', align: 'center', font: '"JetBrains Mono", monospace' });
    for (let i = 0; i < 46; i += 1) {
      context.fillStyle = i % 3 === 0 ? '#1b232c' : (i % 2 ? '#1b232c' : '#d8dde3');
      context.fillRect(w * 0.1 + i * (w * 0.8) / 46, h * 0.55, (w * 0.8) / 46 * (i % 4 === 0 ? 0.9 : 0.5), h * 0.32);
    }
  }, 16, 6);
  if (sticker) {
    sticker.rotation.x = Math.PI / 2; // face down
    sticker.position.set(4, -0.03, 0);
    serialSticker.add(sticker);
  }
  caseBottom.add(serialSticker);
  cutTargets.push(serialSticker);

  // Four long case screws from below, heads flush with the bottom.
  ['1', '2', '3', '4'].forEach((n, index) => {
    const screw = adopt('caseScrew', panScrew('Case screw', { size: 'M2', length: 33 }), ` ${n}`);
    screw.rotation.x = Math.PI;
    screw.position.set((index < 2 ? 1 : -1) * (L / 2 - 2.6), 1.6, (index % 2 === 0 ? 1 : -1) * (W / 2 - 2.6));
    root.add(screw);
    cutTargets.push(screw);
    explode('lid', screw, [0, -14, 0]);
    explode('base', screw, [0, -26, 0]);
  });

  // ---- Motor --------------------------------------------------------------------------------------------
  const motorAt = at('M');
  const [c0, c1] = LAYOUT.motor.y;
  const motorCan = named('motorCan');
  motorCan.add(lathe('motorCan', [
    [6.2, 0], [6.5, 0], [6.5, c1 - c0 - 0.4], [6.1, c1 - c0], [1.5, c1 - c0], [1.5, c1 - c0 + 0.9], [1.1, c1 - c0 + 0.9],
    [1.1, c1 - c0 - 0.3], [5.9, c1 - c0 - 0.3], [6.2, c1 - c0 - 0.6], [6.2, 0],
  ], steel, { segments: 48 }));
  motorCan.position.copy(motorAt).setY(c0);
  root.add(motorCan);
  cutTargets.push(motorCan);

  for (const [index, angle] of [0, Math.PI].entries()) {
    const magnet = named('magnet', ` ${index + 1}`);
    const arc = plateY('magnet', sectorShape(4.75, 6.15, -0.95, 0.95), 12, material(COLORS.magnet, { kind: 'ceramic' }));
    magnet.add(arc);
    magnet.position.copy(motorAt).setY(c0 + 2.4);
    magnet.rotation.y = angle;
    root.add(magnet);
  }

  const [e0, e1] = LAYOUT.motor.capY;
  const motorEndCap = named('motorEndCap');
  const cap = cylinder(6.2, 6.2, e1 - e0, material(COLORS.endCap, { kind: 'plastic' }), 40);
  cap.position.y = (e0 + e1) / 2;
  motorEndCap.add(cap);
  motorEndCap.position.copy(motorAt);
  root.add(motorEndCap);

  const motorTerminal = named('motorTerminal');
  for (const x of [-3.4, 3.4]) {
    const tab = box(1.8, e0 - LAYOUT.pcbY - 0.8 + 0.3, 0.35, material(COLORS.tin, { kind: 'metal' }));
    tab.position.set(x, (LAYOUT.pcbY + 0.8 + e0 + 0.3) / 2, 0);
    motorTerminal.add(tab);
  }
  motorTerminal.position.copy(motorAt);
  root.add(motorTerminal);

  for (const [index, side] of [-1, 1].entries()) {
    const brush = named('brush', ` ${index + 1}`);
    const leaf = box(0.25, 1.4, 5.2, brass, { edges: false });
    leaf.position.set(side * 1.85, 10.6, 1.2);
    leaf.rotation.y = side * 0.18;
    brush.add(leaf);
    brush.position.copy(motorAt);
    root.add(brush);
  }

  // Spinning group: shaft, armature (core + windings), commutator, pinion.
  const rotor = new THREE.Group();
  rotor.position.copy(motorAt);
  root.add(rotor);
  const armature = named('armature');
  const shaft = cylinder(0.75, 0.75, LAYOUT.layerY(0) + FW - 7.6, steel, 16);
  shaft.position.y = (7.6 + LAYOUT.layerY(0) + FW) / 2;
  armature.add(shaft);
  const core = physical('metal', 0x8c9199, { roughness: 0.45 });
  for (let pole = 0; pole < 3; pole += 1) {
    const angle = (pole / 3) * Math.PI * 2;
    const arm = box(3.1, 8.4, 1.5, core, { edges: false });
    arm.position.set(Math.cos(angle) * 2.35, 17.4, -Math.sin(angle) * 2.35);
    arm.rotation.y = angle;
    const shoe = plateY('poleShoe', sectorShape(3.9, 4.45, -0.7, 0.7), 8.4, core);
    shoe.position.y = 13.2;
    shoe.rotation.y = angle;
    const winding = roundedBox(2.3, 6.6, 2.9, copper, { radius: 0.7 });
    winding.position.set(Math.cos(angle) * 2.5, 17.4, -Math.sin(angle) * 2.5);
    winding.rotation.y = angle;
    armature.add(arm, shoe, winding);
  }
  rotor.add(armature);

  const commutator = named('commutator');
  for (let segment = 0; segment < 3; segment += 1) {
    const piece = plateY('commSegment', sectorShape(0.85, 1.7, -0.9, 0.9), 1.8, copper);
    piece.position.y = 9.6;
    piece.rotation.y = (segment / 3) * Math.PI * 2;
    commutator.add(piece);
  }
  rotor.add(commutator);

  const motorPinion = named('motorPinion');
  const pinion = plateY('pinion', gearShape(GEARS.pinion.teeth, M, { bore: 0.5 }), FW, brass);
  pinion.position.y = LAYOUT.layerY(0);
  motorPinion.add(pinion);
  rotor.add(motorPinion);

  // ---- Gear train ---------------------------------------------------------------------------------------
  const gearGroups = {};
  const spread = { gear1: 4, gear2: 8, gear3: 12, outputGear: 16 };
  for (const spec of GEARS.compound) {
    const group = named(spec.id);
    const [low, high] = spec.layers;
    const bore = spec.axis === 'O' ? 1.05 : 0.75;
    const big = plateY(`gear:${spec.big}`, gearShape(spec.big, M, { bore, lightening: 5 }), FW, pom);
    big.position.y = LAYOUT.layerY(low);
    const small = plateY(`gear:${spec.small}:${bore}`, gearShape(spec.small, M, { bore }), FW, pom);
    small.position.y = LAYOUT.layerY(high);
    const hubHeight = LAYOUT.layerY(high) - (LAYOUT.layerY(low) + FW);
    const hub = lathe(`hub:${bore}`, [[bore, 0], [M * spec.small / 2 - M * 1.3, 0], [M * spec.small / 2 - M * 1.3, hubHeight], [bore, hubHeight], [bore, 0]], pom, { segments: 24 });
    hub.position.y = LAYOUT.layerY(low) + FW;
    group.add(big, small, hub);
    group.position.copy(at(spec.axis));
    root.add(group);
    gearGroups[spec.id] = group;
    explode('gears', group, [0, spread[spec.id], 0]);
  }

  // Pin A carries gear 1 and gear 3; it stretches with the gear spread (scaled by the story).
  const gearPin = named('gearPin');
  const pinLength = LAYOUT.layerY(3) + FW + 0.3 - (LAYOUT.layerY(0) - 0.3);
  const pinGeometry = new THREE.CylinderGeometry(0.7, 0.7, 1, 16).translate(0, 0.5, 0);
  const pinMesh = new THREE.Mesh(pinGeometry, steel);
  pinMesh.castShadow = true;
  pinMesh.scale.y = pinLength;
  gearPin.add(pinMesh);
  gearPin.position.copy(at('A', LAYOUT.layerY(0) - 0.3));
  root.add(gearPin);

  // ---- Output: shaft, output gear, spline, horn, screw, pot wiper (all turn together) --------------------
  const output = new THREE.Group();
  output.position.copy(at('O'));
  root.add(output);

  const outputShaft = named('outputShaft');
  const potTop = LAYOUT.pot.y[1];
  const thin = cylinder(0.95, 0.95, LAYOUT.layerY(3) - (potTop - 1.5), steel, 16);
  thin.position.y = (LAYOUT.layerY(3) + potTop - 1.5) / 2;
  const thick = cylinder(2, 2, 37.3 - LAYOUT.layerY(3), steel, 24);
  thick.position.y = (37.3 + LAYOUT.layerY(3)) / 2;
  outputShaft.add(thin, thick);
  output.add(outputShaft);

  const outputGear = named('outputGear');
  const outGear = plateY(`gear:${GEARS.output.teeth}:out`, gearShape(GEARS.output.teeth, M, { bore: 0.75, lightening: 5 }), FW, pom);
  outGear.position.y = LAYOUT.layerY(GEARS.output.layer);
  outputGear.add(outGear);
  output.add(outputGear);
  explode('gears', outputGear, [0, spread.outputGear, 0]);

  const outputSpline = named('outputSpline');
  const spline = plateY('spline', gearShape(SERVO.spline.value, 0.22, { bore: 0.9 }), LAYOUT.splineTop - 37.3, material(0xd6b25a, { kind: 'gold' }));
  spline.position.y = 37.3;
  outputSpline.add(spline);
  output.add(outputSpline);

  const horn = named('horn');
  const hornWhite = physical('plastic', 0xf1eee6, { roughness: 0.5, clearcoat: 0.1 });
  const hub = cylinder(3.8, 3.8, 3.2, hornWhite, 40);
  hub.position.y = 38.8 + 1.6;
  const longArm = roundedRect(30, 4.4, 2.2);
  for (const x of [6, 8.5, 11, 13.5]) for (const s of [1, -1]) longArm.holes.push(circlePath(s * x, 0, 0.55));
  const shortArm = roundedRect(22, 4.4, 2.2);
  for (const x of [6, 8.5]) for (const s of [1, -1]) shortArm.holes.push(circlePath(s * x, 0, 0.55));
  const armA = plateY('hornLong', longArm, 1.6, hornWhite);
  armA.position.y = 40.2;
  const armB = plateY('hornShort', shortArm, 1.58, hornWhite);
  armB.position.y = 40.21;
  armB.rotation.y = Math.PI / 2;
  horn.add(hub, armA, armB);
  output.add(horn);
  explode('lid', horn, [0, 30, 0]);

  const hornScrew = adopt('hornScrew', panScrew('Horn screw', { size: 'M2_5', length: 6 }));
  hornScrew.position.y = 42.0;
  output.add(hornScrew);
  explode('lid', hornScrew, [0, 36, 0]);

  // ---- Potentiometer: housing (cut to show the track), track, wiper on the shaft ---------------------------
  const [p0, p1] = LAYOUT.pot.y;
  const pr = LAYOUT.pot.radius;
  const pot = named('pot');
  const housing = lathe('potHousing', [
    [1.3, 0], [pr, 0], [pr, p1 - p0], [1.3, p1 - p0], [1.3, p1 - p0 - 0.6], [pr - 0.6, p1 - p0 - 0.6], [pr - 0.6, 0.6], [1.3, 0.6], [1.3, 0],
  ], material(0x30343c, { kind: 'plastic' }), { segments: 40 });
  housing.position.y = p0;
  pot.add(housing);
  for (const x of [-2.5, 0, 2.5]) {
    const leg = box(0.6, p0 - (LAYOUT.pcbY + 0.8), 0.25, material(COLORS.tin, { kind: 'metal' }), { edges: false });
    leg.position.set(x, (p0 + LAYOUT.pcbY + 0.8) / 2, -pr + 0.6);
    pot.add(leg);
  }
  pot.position.copy(at('O'));
  root.add(pot);
  cutTargets.push(pot);

  const potTrack = named('potTrack');
  potTrack.add(lathe('potTrack', [[2.4, 0], [4.6, 0], [4.6, 0.3], [2.4, 0.3], [2.4, 0]], material(COLORS.carbon, { kind: 'matte' }), { segments: 40 }));
  potTrack.position.copy(at('O', p1 - 1.6));
  root.add(potTrack);

  const potWiper = named('potWiper');
  const blade = box(2.6, 0.15, 0.8, brass, { edges: false });
  blade.position.set(3.4, p1 - 1.2, 0);
  const collar = cylinder(1.3, 1.3, 0.6, brass, 16, { edges: false });
  collar.position.y = p1 - 1.1;
  potWiper.add(blade, collar);
  output.add(potWiper);

  // ---- Control board ------------------------------------------------------------------------------------
  const board = new THREE.Group();
  board.name = 'board';
  root.add(board);
  explode('base', board, [0, -11, 0]);
  const top = LAYOUT.pcbY + 0.8;

  const pcb = named('pcb');
  const plate = roundedBox(L - 2 * WALL - 1, 0.8, W - 2 * WALL - 0.8, material(COLORS.pcb, { kind: 'pcb' }), { radius: 0.25 });
  plate.position.y = LAYOUT.pcbY + 0.4;
  pcb.add(plate);
  if (hasDom()) {
    const silk = faceLabel((context, w, h) => text(context, `${SERVO.name} CTRL · REV B`, w / 2, h / 2, h * 0.7, { align: 'center', color: '#e8eef0', weight: 600 }), 13, 1.5);
    silk.rotation.x = -Math.PI / 2;
    silk.position.set(6, top + 0.02, 6.6);
    pcb.add(silk);
  }
  board.add(pcb);

  const leadMaterial = material(COLORS.tin, { kind: 'metal' });
  const chipMaterial = material(COLORS.chip, { kind: 'plastic' });
  const controlIC = named('controlIC');
  const icBody = roundedBox(9.9, 1.5, 3.9, chipMaterial, { radius: 0.15 });
  icBody.position.set(-0.5, top + 0.95, -3.5);
  controlIC.add(icBody);
  for (let i = 0; i < 8; i += 1) {
    for (const side of [-1, 1]) {
      const lead = box(0.42, 0.25, 1.1, leadMaterial, { edges: false });
      lead.position.set(-0.5 - 4.445 + i * 1.27, top + 0.3, -3.5 + side * 2.4);
      controlIC.add(lead);
    }
  }
  const dot = cylinder(0.3, 0.3, 0.05, material(0x2a2c31, { kind: 'matte' }), 12, { edges: false });
  dot.position.set(-4.6, top + 1.72, -4.6);
  controlIC.add(dot);
  if (hasDom()) {
    const marking = faceLabel((context, w, h) => {
      text(context, 'SV18A', w / 2, h * 0.34, h * 0.34, { align: 'center', color: '#c9ced6', weight: 600, font: '"JetBrains Mono", monospace' });
      text(context, '2612 K', w / 2, h * 0.72, h * 0.26, { align: 'center', color: '#8d939c', weight: 600, font: '"JetBrains Mono", monospace' });
    }, 6, 2.6);
    marking.rotation.x = -Math.PI / 2;
    marking.position.set(-0.5, top + 1.71, -3.5);
    controlIC.add(marking);
  }
  board.add(controlIC);

  const hBridge = named('hBridge');
  for (const z of [4.6, -4.6]) {
    const pkg = roundedBox(2.9, 1.1, 1.6, chipMaterial, { radius: 0.1 });
    pkg.position.set(-12, top + 0.65, z);
    hBridge.add(pkg);
    for (let i = 0; i < 3; i += 1) {
      for (const side of [-1, 1]) {
        const lead = box(0.4, 0.2, 0.7, leadMaterial, { edges: false });
        lead.position.set(-12 - 0.95 + i * 0.95, top + 0.2, z + side * 1.05);
        hBridge.add(lead);
      }
    }
  }
  board.add(hBridge);

  const chipPart = (group, size, color, position) => {
    const [w, h, d] = size;
    const body = box(w - 0.5, h, d, material(color, { kind: 'ceramic' }), { edges: false });
    body.position.set(position[0], top + h / 2, position[1]);
    group.add(body);
    for (const side of [-1, 1]) {
      const end = box(0.3, h + 0.04, d + 0.04, leadMaterial, { edges: false });
      end.position.set(position[0] + side * (w / 2 - 0.15), top + h / 2, position[1]);
      group.add(end);
    }
  };
  const resistor = named('resistor');
  for (const position of [[6.5, 3.6], [9, 3.6], [11.5, 3.6], [14, -1.2], [14.5, 4.6], [-3.5, 5.2]]) chipPart(resistor, [1.6, 0.45, 0.8], 0x141518, position);
  board.add(resistor);
  const capacitor = named('capacitor');
  for (const position of [[3.5, 5.6], [-8.5, 6.3], [15, -5.4]]) chipPart(capacitor, [2.0, 1.0, 1.25], COLORS.ceramic, position);
  board.add(capacitor);

  const traces = named('traces');
  const copperTrace = physical('gold', 0xd69a4c, { roughness: 0.35 });
  const runs = [
    [[-15.5, -1.1], [-12, -1.1], [-12, -3.4]],
    [[-15.5, 0], [-14, 0], [-14, 2.2], [-12, 2.2], [-12, 3.4]],
    [[-15.5, 1.1], [-14.8, 1.1], [-14.8, 7.0], [-3.5, 7.0], [-3.5, -1.2]],
    [[-10.6, -4.6], [-9.65, -4.6], [-9.65, -0.6]],
    [[-10.6, 4.6], [-2.85, 4.6], [-2.85, 0.6]],
    [[-5.5, -3.5], [-8, -3.5], [-8, -6.6], [-12, -6.6], [-12, -5.8]],
    [[4.45, -2.2], [8.25, -2.2], [8.25, -4.6]],
    [[4.45, -4.6], [5.75, -4.6]],
    [[4.45, -3.4], [10.75, -3.4], [10.75, -4.6]],
    [[0, -1.5], [0, 3.6], [5.7, 3.6]],
    [[12.3, 3.6], [14.5, 3.6], [14.5, 3.8]],
    [[14, -2.2], [14, -4.4], [15, -4.4]],
  ];
  for (const run of runs) {
    for (let i = 1; i < run.length; i += 1) {
      const [x0, z0] = run[i - 1];
      const [x1, z1] = run[i];
      const length = Math.hypot(x1 - x0, z1 - z0) + 0.35;
      const segment = box(length, 0.04, 0.35, copperTrace, { edges: false });
      segment.position.set((x0 + x1) / 2, top + 0.02, (z0 + z1) / 2);
      segment.rotation.y = -Math.atan2(z1 - z0, x1 - x0);
      segment.castShadow = false;
      traces.add(segment);
    }
  }
  for (const z of [-1.1, 0, 1.1]) {
    const pad = box(1.2, 0.06, 0.8, leadMaterial, { edges: false });
    pad.position.set(-15.5, top + 0.03, z);
    traces.add(pad);
  }
  board.add(traces);

  // ---- Cable: gland in the end wall, three wires (rebuilt when the board moves), connector on the floor ----
  const cableGland = named('cableGland');
  const glandBody = roundedBox(2.6, 3.2, 5.2, rubber, { radius: 0.6 });
  glandBody.position.set(-L / 2 - 0.4, 8.8, 0);
  cableGland.add(glandBody);
  root.add(cableGland);

  const wireDefs = [['wireGround', COLORS.brown, -1.1], ['wirePower', COLORS.red, 0], ['wireSignal', COLORS.orange, 1.1]];
  const wireGroups = wireDefs.map(([ref]) => {
    const group = named(ref);
    root.add(group);
    return group;
  });
  const wirePath = (dz, drop) => [
    [-15.5, top + 0.35 - drop, dz], [-17.6, 6.4 - drop * 0.4, dz], [-18.8, 8.8, dz], [-22.6, 8.8, dz], [-27, 8, dz],
    [-33, 0, dz + 1], [-38, -16, dz + 3], [-44, -27.6, dz + 6], [-52, FLOOR_Y + 1.3, dz + 8], [-62, FLOOR_Y + 1.3, dz + 8],
  ].map(([x, y, z]) => new THREE.Vector3(x, y, z));
  let lastDrop = null;
  const rebuildCable = (drop) => {
    if (lastDrop !== null && Math.abs(drop - lastDrop) < 0.05) return;
    lastDrop = drop;
    wireDefs.forEach(([, color, dz], index) => {
      const group = wireGroups[index];
      for (const child of [...group.children]) {
        child.geometry.dispose();
        group.remove(child);
      }
      group.add(wire(wirePath(dz, drop), color, 0.5, 2.5));
    });
  };
  rebuildCable(0);

  const connector = named('connector');
  const housingBody = roundedBox(15, 2.6, 7.8, material(0x1c1d21, { kind: 'plastic' }), { radius: 0.35 });
  housingBody.position.set(-69.5, FLOOR_Y + 1.3, 8);
  const latch = roundedBox(4, 0.6, 2.4, material(0x1c1d21, { kind: 'plastic' }), { radius: 0.2 });
  latch.position.set(-72, FLOOR_Y + 2.85, 8);
  connector.add(housingBody, latch);
  for (const z of [-2.54, 0, 2.54]) {
    const socket = box(0.2, 1.1, 1.1, material(0x08090b, { kind: 'matte' }), { edges: false });
    socket.position.set(-77.02, FLOOR_Y + 1.3, 8 + z);
    const contact = box(0.1, 0.4, 0.4, brass, { edges: false });
    contact.position.set(-77.1, FLOOR_Y + 1.3, 8 + z);
    connector.add(socket, contact);
  }
  root.add(connector);

  return {
    root,
    refs,
    channels,
    cutTargets,
    floorY: FLOOR_Y,
    spin: { output, rotor, gears: gearGroups },
    gearPin: { mesh: pinMesh, length: pinLength, spreadTop: spread.gear3 },
    rebuildCable,
  };
}
