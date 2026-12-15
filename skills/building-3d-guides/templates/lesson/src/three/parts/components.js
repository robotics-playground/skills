import * as THREE from 'three';
import { box, cylinder, mesh, part, toon } from '../toon.js';

// All dimensions in mm. Source per value: datasheet, listing or estimate. Visual only.
const LEAD_COLOR = 0xb9bec6;
const LEAD_RADIUS = 0.3;
export const BAND_COLORS = {
  black: 0x1a1a1a, brown: 0x6b3d1e, red: 0xc8302c, orange: 0xe8762c, yellow: 0xf2c230,
  green: 0x2f8f4e, blue: 0x2f5fbf, violet: 0x8a4fbf, gold: 0xc9a43a,
};

function lead(from, to) {
  const length = from.distanceTo(to);
  const rod = cylinder(LEAD_RADIUS, LEAD_RADIUS, length, LEAD_COLOR, 8, { edges: false });
  rod.position.copy(from).add(to).multiplyScalar(0.5);
  rod.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), to.clone().sub(from).normalize());
  return rod;
}

const RESISTOR = {
  pitch: 10.16, // KiCad R_Axial_DIN0207 footprint (datasheet)
  bodyLength: 6.3, // DIN0207 (datasheet)
  bodyRadius: 1.25, // DIN0207 2.5 mm diameter (datasheet)
  height: 1.6, // body axis above board (estimate)
};

/** Axial resistor along local X. Pins `a` (-X) and `b` (+X) at the board surface. */
export function resistor(label, bands, { ghost = false } = {}) {
  const { pitch, bodyLength, bodyRadius, height } = RESISTOR;
  const precision = bands.length === 5;
  const group = part(label, { a: new THREE.Vector3(-pitch / 2, 0, 0), b: new THREE.Vector3(pitch / 2, 0, 0) });
  const opacity = ghost ? 0.35 : 1;
  const body = cylinder(bodyRadius, bodyRadius, bodyLength, toon(precision ? 0x7fb0de : 0xe3cfa4, { opacity }), 20);
  body.rotation.z = Math.PI / 2;
  body.position.y = height;
  group.add(body);

  const bandOffsets = precision ? [-2.2, -1.35, -0.5, 0.35, 2.2] : [-2.0, -1.1, -0.2, 2.0];
  bands.forEach((name, index) => {
    const band = cylinder(bodyRadius * 1.05, bodyRadius * 1.05, 0.5, toon(BAND_COLORS[name], { opacity }), 20, { edges: false });
    band.rotation.z = Math.PI / 2;
    band.position.set(bandOffsets[index], height, 0);
    group.add(band);
  });

  for (const side of [-1, 1]) {
    const bodyEnd = new THREE.Vector3((side * bodyLength) / 2, height, 0);
    const corner = new THREE.Vector3((side * pitch) / 2, height, 0);
    group.add(lead(bodyEnd, corner), lead(corner, new THREE.Vector3((side * pitch) / 2, -1, 0)));
  }
  return group;
}

const TO92 = {
  radius: 2.3, // TO-92 body 4.6 mm wide (datasheet, typical)
  flat: 1.0, // flat face distance from the axis (estimate)
  height: 4.6, // body height (datasheet, typical)
  legLength: 3.0, // above board (estimate)
  pitch: 2.54, // TO-92 legs (1.27 mm, datasheet) bent out to the 2.54 mm perfboard grid
};

/** TO-92 transistor, flat face toward +Z, pins E, B, C from -X to +X. */
export function transistor(label) {
  const { radius, flat, height, legLength, pitch } = TO92;
  const group = part(label, {
    E: new THREE.Vector3(-pitch, 0, 0), B: new THREE.Vector3(0, 0, 0), C: new THREE.Vector3(pitch, 0, 0),
  });
  const shape = new THREE.Shape();
  const flatAngle = Math.asin(flat / radius);
  // Arc over the top from the right end of the flat chord (y = -flat) to its left end.
  shape.absarc(0, 0, radius, -flatAngle, Math.PI + flatAngle, false);
  shape.closePath();
  const geometry = new THREE.ExtrudeGeometry(shape, { depth: height, bevelEnabled: false, curveSegments: 24 });
  const body = mesh(geometry, 0x26282d);
  body.rotation.x = -Math.PI / 2;
  body.position.y = legLength;
  group.add(body);
  for (const x of [-pitch, 0, pitch]) {
    group.add(lead(new THREE.Vector3(x, -1, 0), new THREE.Vector3(x, legLength + 0.5, 0)));
  }
  return group;
}

/** Disc ceramic capacitor (104), pins `a`, `b` one grid hole apart along X (2.5 mm leads fit 2.54 mm). */
export function capacitor(label) {
  const group = part(label, { a: new THREE.Vector3(-1.27, 0, 0), b: new THREE.Vector3(1.27, 0, 0) });
  const disc = cylinder(1.9, 1.9, 1.6, 0xe9a23b, 20);
  disc.rotation.x = Math.PI / 2;
  disc.position.y = 4.2;
  group.add(disc);
  for (const x of [-1.27, 1.27]) group.add(lead(new THREE.Vector3(x, -1, 0), new THREE.Vector3(x * 0.5, 3, 0)));
  return group;
}

const XH = {
  pitch: 2.54, // JST XH is 2.5 mm (datasheet); up to 4 pins fit the 2.54 mm grid
  extraWidth: 4.9, // B?B-XH-A width = (n-1) x 2.5 + 4.9 (datasheet)
  depth: 5.75, // (datasheet)
  height: 7.0, // (datasheet)
  wall: 0.6, // (estimate)
};
const XH_WHITE = 0xf3eee3;

/** JST XH vertical header. Pins 1..n along X, pin 1 at -X. */
export function xhHeader(label, count) {
  const { pitch, extraWidth, depth, height, wall } = XH;
  const width = (count - 1) * pitch + extraWidth;
  const pins = {};
  for (let pin = 1; pin <= count; pin += 1) pins[pin] = new THREE.Vector3((pin - 1 - (count - 1) / 2) * pitch, 0, 0);
  const group = part(label, pins);
  const base = box(width, 1.5, depth, XH_WHITE);
  base.position.y = 0.75;
  group.add(base);
  const walls = [
    [width, height, wall, 0, -depth / 2 + wall / 2],
    [width, height * 0.8, wall, 0, depth / 2 - wall / 2],
    [wall, height, depth, -width / 2 + wall / 2, 0],
    [wall, height, depth, width / 2 - wall / 2, 0],
  ];
  for (const [w, h, d, x, z] of walls) {
    const piece = box(w, h, d, XH_WHITE);
    piece.position.set(x, h / 2, z);
    group.add(piece);
  }
  for (const position of Object.values(pins)) {
    const post = box(0.64, 6, 0.64, 0xd8b45a, { edges: false });
    post.position.set(position.x, 3, 0);
    group.add(post);
  }
  return group;
}

/** XH plug housing that sits in a header. Wire exit points `w1..wn` on its top. */
export function xhPlug(label, count) {
  const { pitch } = XH;
  const width = (count - 1) * pitch + 3.6;
  const pins = {};
  for (let pin = 1; pin <= count; pin += 1) pins[`w${pin}`] = new THREE.Vector3((pin - 1 - (count - 1) / 2) * pitch, 9.6, 0);
  const group = part(label, pins);
  const body = box(width, 8, 4.2, XH_WHITE);
  body.position.y = 5.6;
  group.add(body);
  return group;
}

const KF301 = {
  pitch: 5.08, // KF301 5.0 mm (listing) fits two grid holes
  width: 10.0, // 2P body (estimate)
  depth: 7.6, // (estimate)
  height: 10.0, // (estimate)
};

/** KF301 2P screw terminal. Pins 1, 2 along X. Wire entries face +Z. */
export function screwTerminal(label) {
  const { pitch, width, depth, height } = KF301;
  const group = part(label, { 1: new THREE.Vector3(-pitch / 2, 0, 0), 2: new THREE.Vector3(pitch / 2, 0, 0) });
  const body = box(width, height, depth, 0x3a77c9);
  body.position.y = height / 2;
  group.add(body);
  for (const x of [-pitch / 2, pitch / 2]) {
    const screw = cylinder(1.6, 1.6, 0.6, 0xc9ced6, 16);
    screw.position.set(x, height + 0.3, -0.6);
    const slot = box(2.6, 0.3, 0.5, 0x6b7280, { edges: false });
    slot.position.set(x, height + 0.65, -0.6);
    const entry = box(3.0, 2.8, 0.4, 0x16233d, { edges: false });
    entry.position.set(x, 3.0, depth / 2);
    group.add(screw, slot, entry);
  }
  return group;
}

const HEADER_PITCH = 2.54; // 0.1 inch (datasheet)

/** 1 x n female socket. Pins 1..n along X, pin 1 at -X. */
export function femaleSocket(label, count) {
  const pins = {};
  for (let pin = 1; pin <= count; pin += 1) pins[pin] = new THREE.Vector3((pin - 1 - (count - 1) / 2) * HEADER_PITCH, 0, 0);
  const group = part(label, pins);
  const body = box(count * HEADER_PITCH, 8.5, HEADER_PITCH, 0x1f2024);
  body.position.y = 4.25;
  group.add(body);
  for (const position of Object.values(pins)) {
    const hole = box(1.0, 0.05, 1.0, 0x55575e, { edges: false });
    hole.position.set(position.x, 8.53, 0);
    group.add(hole);
  }
  return group;
}

export { HEADER_PITCH };
