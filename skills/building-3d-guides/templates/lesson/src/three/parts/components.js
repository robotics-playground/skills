import * as THREE from 'three';
import { box, cylinder, decal, lathe, mesh, roundedBox, textTexture } from '@core/geometry.js';
import { part } from '@core/part.js';

// All dimensions in mm. Source per value: datasheet, listing or estimate. Visual only.
const LEAD_COLOR = 0xb9bec6;
const LEAD_RADIUS = 0.3; // 0.6 mm tinned copper lead (datasheet, typical)
const GOLD = 0xd8b45a;
export const BAND_COLORS = {
  black: 0x1a1a1a, brown: 0x6b3d1e, red: 0xc8302c, orange: 0xe8762c, yellow: 0xf2c230,
  green: 0x2f8f4e, blue: 0x2f5fbf, violet: 0x8a4fbf, grey: 0x8a8d93, white: 0xf2f2f2, gold: 0xc9a43a,
};

/** Resistor colour bands for a value in ohms: 4-band 5 % code (two digits, multiplier, gold). Pure. */
export function resistorBands(ohms) {
  const names = ['black', 'brown', 'red', 'orange', 'yellow', 'green', 'blue', 'violet', 'grey', 'white'];
  let exponent = 0;
  let value = ohms;
  while (value >= 100) {
    value /= 10;
    exponent += 1;
  }
  while (value < 10 && exponent > 0) {
    value *= 10;
    exponent -= 1;
  }
  const digits = Math.round(value);
  return [names[Math.floor(digits / 10)], names[digits % 10], names[exponent], 'gold'];
}

function lead(from, to) {
  const length = from.distanceTo(to);
  const rod = cylinder(LEAD_RADIUS, LEAD_RADIUS, length, LEAD_COLOR, 8, { edges: false, kind: 'metal' });
  rod.position.copy(from).add(to).multiplyScalar(0.5);
  rod.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), to.clone().sub(from).normalize());
  return rod;
}

const RESISTOR = {
  pitch: 10.16, // KiCad R_Axial_DIN0207 footprint (datasheet)
  bodyLength: 6.3, // DIN0207 (datasheet)
  capRadius: 1.25, // DIN0207 2.5 mm diameter at the end caps (datasheet)
  waistRadius: 1.1, // body between the caps (estimate)
  height: 1.6, // body axis above board (estimate)
};

// Dog-bone profile of a DIN0207 body, along local Y: [radius, y].
const RESISTOR_PROFILE = (() => {
  const { bodyLength, capRadius, waistRadius } = RESISTOR;
  const half = bodyLength / 2;
  return [[0, -half], [capRadius * 0.7, -half], [capRadius, -half + 0.3], [capRadius, -half + 1.1], [waistRadius, -half + 1.6],
    [waistRadius, half - 1.6], [capRadius, half - 1.1], [capRadius, half - 0.3], [capRadius * 0.7, half], [0, half]];
})();

function bodyRadiusAt(x) {
  const { bodyLength, capRadius, waistRadius } = RESISTOR;
  const fromEnd = bodyLength / 2 - Math.abs(x);
  if (fromEnd <= 1.1) return capRadius;
  if (fromEnd >= 1.6) return waistRadius;
  return capRadius + ((waistRadius - capRadius) * (fromEnd - 1.1)) / 0.5;
}

/** Axial resistor along local X. Pins `a` (-X) and `b` (+X) at the board surface. `bands`: colour names. */
export function resistor(label, bands, { ref } = {}) {
  const { pitch, bodyLength, height } = RESISTOR;
  const precision = bands.length === 5;
  const group = part(label, { a: new THREE.Vector3(-pitch / 2, 0, 0), b: new THREE.Vector3(pitch / 2, 0, 0) }, { ref });
  const body = lathe('resistor-din0207', RESISTOR_PROFILE, precision ? 0x7fb0de : 0xe3cfa4, { kind: 'paint' });
  body.rotation.z = Math.PI / 2;
  body.position.y = height;
  group.add(body);

  const bandOffsets = precision ? [-2.2, -1.35, -0.5, 0.35, 2.2] : [-2.15, -1.2, -0.3, 2.15];
  bands.forEach((name, index) => {
    const x = bandOffsets[index];
    const radius = Number((bodyRadiusAt(x) + 0.04).toFixed(2));
    const band = cylinder(radius, radius, 0.45, BAND_COLORS[name], 20, { edges: false, kind: 'paint' });
    band.rotation.z = Math.PI / 2;
    band.position.set(x, height, 0);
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

function to92Shape() {
  const { radius, flat } = TO92;
  const shape = new THREE.Shape();
  const flatAngle = Math.asin(flat / radius);
  // Arc over the top from the right end of the flat chord (y = -flat) to its left end.
  shape.absarc(0, 0, radius, -flatAngle, Math.PI + flatAngle, false);
  shape.closePath();
  return shape;
}

/** TO-92 transistor, flat face (with marking) toward +Z, pins E, B, C from -X to +X. */
export function transistor(label, { ref, marking = ['2N', '3904'] } = {}) {
  const { flat, height, legLength, pitch } = TO92;
  const group = part(label, {
    E: new THREE.Vector3(-pitch, 0, 0), B: new THREE.Vector3(0, 0, 0), C: new THREE.Vector3(pitch, 0, 0),
  }, { ref });
  const bevel = 0.15;
  const geometry = new THREE.ExtrudeGeometry(to92Shape(), { depth: height - 2 * bevel, bevelEnabled: true, bevelSize: bevel, bevelThickness: bevel, bevelSegments: 2, curveSegments: 24 });
  const body = mesh(geometry, 0x26282d, { kind: 'matte', threshold: 45 });
  body.rotation.x = -Math.PI / 2;
  body.position.y = legLength + bevel;
  group.add(body);
  const text = decal(textTexture((context, width, pixelHeight) => {
    context.fillStyle = '#d9dde3';
    context.font = `600 ${pixelHeight * 0.32}px "JetBrains Mono", monospace`;
    context.textAlign = 'center';
    marking.forEach((line, index) => context.fillText(line, width / 2, pixelHeight * (0.42 + index * 0.36)));
  }, 96, 96), 3.0, 3.0);
  text.rotation.x = 0; // plane faces +Z: the flat face
  text.position.set(0, legLength + height / 2, flat + bevel + 0.03);
  group.add(text);
  for (const x of [-pitch, 0, pitch]) {
    // Legs leave the body 1.27 mm apart and bend out to the 2.54 mm grid.
    const exit = new THREE.Vector3(x / 2, legLength + 0.2, 0);
    const bend = new THREE.Vector3(x, legLength * 0.45, 0);
    group.add(lead(exit, bend), lead(bend, new THREE.Vector3(x, -1, 0)));
  }
  return group;
}

/** Disc ceramic capacitor (104), pins `a`, `b` one grid hole apart along X (2.5 mm leads fit 2.54 mm). */
export function capacitor(label, { ref } = {}) {
  const group = part(label, { a: new THREE.Vector3(-1.27, 0, 0), b: new THREE.Vector3(1.27, 0, 0) }, { ref });
  const disc = cylinder(1.9, 1.9, 1.6, 0xe9a23b, 20, { kind: 'ceramic' });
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
  post: 0.64, // square post (datasheet)
};
const XH_WHITE = 0xf3eee3;

/** JST XH vertical header. Pins 1..n along X, pin 1 at -X. Lock ramp on the back wall (-Z). */
export function xhHeader(label, count, { ref } = {}) {
  const { pitch, extraWidth, depth, height, wall, post } = XH;
  const width = (count - 1) * pitch + extraWidth;
  const pins = {};
  for (let pin = 1; pin <= count; pin += 1) pins[pin] = new THREE.Vector3((pin - 1 - (count - 1) / 2) * pitch, 0, 0);
  const group = part(label, pins, { ref });
  const base = roundedBox(width, 1.5, depth, XH_WHITE, { radius: 0.2 });
  base.position.y = 0.75;
  group.add(base);
  const walls = [
    [width, height, wall, 0, -depth / 2 + wall / 2],
    [width, height * 0.8, wall, 0, depth / 2 - wall / 2],
    [wall, height, depth, -width / 2 + wall / 2, 0],
    [wall, height, depth, width / 2 - wall / 2, 0],
  ];
  for (const [w, h, d, x, z] of walls) {
    const piece = roundedBox(w, h, d, XH_WHITE, { radius: 0.12 });
    piece.position.set(x, h / 2, z);
    group.add(piece);
  }
  const ramp = box(width * 0.4, 1.4, 0.6, XH_WHITE); // friction lock (estimate)
  ramp.position.set(0, height - 1.8, -depth / 2 - 0.3);
  group.add(ramp);
  for (const position of Object.values(pins)) {
    const postMesh = box(post, 6, post, GOLD, { edges: false, kind: 'gold' });
    postMesh.position.set(position.x, 3, 0);
    group.add(postMesh);
  }
  return group;
}

/** XH plug housing that sits in a header. Wire exit points `w1..wn` on its top. */
export function xhPlug(label, count, { ref } = {}) {
  const { pitch } = XH;
  const width = (count - 1) * pitch + 3.6;
  const pins = {};
  for (let pin = 1; pin <= count; pin += 1) pins[`w${pin}`] = new THREE.Vector3((pin - 1 - (count - 1) / 2) * pitch, 9.6, 0);
  const group = part(label, pins, { ref });
  const body = roundedBox(width, 8, 4.2, XH_WHITE, { radius: 0.3 });
  body.position.y = 5.6;
  group.add(body);
  for (const position of Object.values(pins)) {
    const crimp = box(1.6, 0.3, 1.6, 0x55575e, { edges: false });
    crimp.position.set(position.x, 9.62, 0);
    group.add(crimp);
  }
  const latch = box(width * 0.5, 2.4, 0.5, XH_WHITE);
  latch.position.set(0, 6.5, -2.35);
  group.add(latch);
  return group;
}

const KF301 = {
  pitch: 5.08, // KF301 5.0 mm (listing) fits two grid holes
  width: 10.0, // 2P body (estimate)
  depth: 7.6, // (estimate)
  height: 10.0, // (estimate)
  screwRadius: 1.6, // M2.5 combination head (estimate)
};

/** KF301 2P screw terminal. Pins 1, 2 along X. Wire entries face +Z. */
export function screwTerminal(label, { ref } = {}) {
  const { pitch, width, depth, height, screwRadius } = KF301;
  const group = part(label, { 1: new THREE.Vector3(-pitch / 2, 0, 0), 2: new THREE.Vector3(pitch / 2, 0, 0) }, { ref });
  const body = roundedBox(width, height, depth, 0x3a77c9, { radius: 0.5 });
  body.position.y = height / 2;
  group.add(body);
  const seam = box(0.25, height * 0.9, depth + 0.02, 0x2f62a8, { edges: false });
  seam.position.y = height * 0.45;
  group.add(seam);
  for (const x of [-pitch / 2, pitch / 2]) {
    const well = cylinder(screwRadius + 0.3, screwRadius + 0.3, 0.3, 0x2b5590, 20, { edges: false });
    well.position.set(x, height + 0.02, -0.6);
    const screw = cylinder(screwRadius, screwRadius, 0.6, 0xc9ced6, 20, { kind: 'metal' });
    screw.position.set(x, height + 0.2, -0.6);
    const slot = box(2.6, 0.3, 0.45, 0x5b616b, { edges: false, kind: 'metal' });
    slot.position.set(x, height + 0.5, -0.6);
    const cross = slot.clone();
    cross.rotation.y = Math.PI / 2;
    cross.scale.set(0.6, 1, 1);
    const entry = box(3.0, 2.8, 0.4, 0x16233d, { edges: false });
    entry.position.set(x, 3.0, depth / 2);
    const clamp = box(2.4, 0.6, 0.45, 0xc9ced6, { edges: false, kind: 'metal' });
    clamp.position.set(x, 2.0, depth / 2 + 0.03);
    group.add(well, screw, slot, cross, entry, clamp);
  }
  return group;
}

const HEADER_PITCH = 2.54; // 0.1 inch (datasheet)
const SOCKET_HEIGHT = 8.5; // female header body (datasheet, typical)

/** 1 x n female socket. Pins 1..n along X, pin 1 at -X (marked by a notch). */
export function femaleSocket(label, count, { ref } = {}) {
  const pins = {};
  for (let pin = 1; pin <= count; pin += 1) pins[pin] = new THREE.Vector3((pin - 1 - (count - 1) / 2) * HEADER_PITCH, 0, 0);
  const group = part(label, pins, { ref });
  const body = roundedBox(count * HEADER_PITCH, SOCKET_HEIGHT, HEADER_PITCH, 0x1f2024, { radius: 0.18 });
  body.position.y = SOCKET_HEIGHT / 2;
  group.add(body);
  for (const position of Object.values(pins)) {
    const hole = box(1.0, 0.05, 1.0, 0x0c0d10, { edges: false });
    hole.position.set(position.x, SOCKET_HEIGHT + 0.03, 0);
    const contact = box(0.5, 0.05, 0.5, GOLD, { edges: false, kind: 'gold' });
    contact.position.set(position.x, SOCKET_HEIGHT + 0.04, 0);
    group.add(hole, contact);
  }
  const notch = box(0.5, 1.2, 0.3, 0x0c0d10, { edges: false });
  notch.position.set(pins[1].x, SOCKET_HEIGHT - 0.6, HEADER_PITCH / 2 + 0.05);
  group.add(notch);
  return group;
}

export { HEADER_PITCH, SOCKET_HEIGHT };
