// Tugger AMR with three tote carts. Forward is local +X, floor y = 0. Units: m. // (estimate, typical cart tugger)
import * as THREE from 'three';
import { cylinder, decal, roundedBox } from '@core/geometry.js';
import { PALETTE } from '../palette.js';
import { tote } from './amr.js';
import { labelTexture } from './facilities.js';

const named = (object, name) => {
  object.name = name;
  return object;
};

function wheel(radius, width, name) {
  const group = named(new THREE.Group(), name);
  const tyre = named(cylinder(radius, radius, width, PALETTE.rubber, 20, { kind: 'rubber' }), 'Tyre');
  const hub = named(cylinder(radius * 0.5, radius * 0.5, width + 0.006, PALETTE.metal, 14, { kind: 'metal' }), 'Hub');
  group.add(tyre, hub);
  group.rotation.x = Math.PI / 2;
  return group;
}

/** Tugger body: 1.3 x 0.75 m, yellow, with lidar, beacon, status ring, tow hitch. Returns handles for the scene. */
export function buildTugger(id) {
  const group = new THREE.Group();
  group.name = id;
  const body = named(roundedBox(1.3, 0.42, 0.74, PALETTE.yellow, { radius: 0.08, segments: 3, kind: 'paint' }), 'Body');
  body.position.y = 0.31;
  const skirt = named(roundedBox(1.24, 0.1, 0.7, PALETTE.dark, { radius: 0.03, kind: 'matte' }), 'Skirt');
  skirt.position.y = 0.1;
  const hood = named(roundedBox(0.5, 0.12, 0.6, PALETTE.dark, { radius: 0.04, kind: 'plastic' }), 'Sensor hood');
  hood.position.set(0.32, 0.58, 0);
  const bumper = named(roundedBox(0.06, 0.12, 0.7, PALETTE.rubber, { radius: 0.02, kind: 'rubber' }), 'Front bumper');
  bumper.position.set(0.66, 0.17, 0);
  group.add(body, skirt, hood, bumper);

  const ringMaterial = new THREE.MeshBasicMaterial({ color: PALETTE.grey });
  const ring = named(new THREE.Mesh(new THREE.BoxGeometry(1.32, 0.03, 0.76), ringMaterial), 'Status light band');
  ring.position.y = 0.46;
  group.add(ring);

  const lidarHead = named(cylinder(0.06, 0.065, 0.07, 0x1a1f2b, 24, { kind: 'plastic' }), 'Lidar head');
  lidarHead.position.set(0.42, 0.68, 0);
  const beaconBase = named(cylinder(0.04, 0.05, 0.04, PALETTE.dark, 16), 'Beacon base');
  beaconBase.position.set(-0.45, 0.54, 0.22);
  const beaconMaterial = new THREE.MeshBasicMaterial({ color: PALETTE.amber });
  const beacon = named(new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.07, 16), beaconMaterial), 'Beacon light');
  beacon.position.set(-0.45, 0.59, 0.22);
  const estop = named(cylinder(0.03, 0.035, 0.025, PALETTE.red, 16, { kind: 'plastic' }), 'E-stop button');
  estop.position.set(-0.45, 0.535, -0.2);
  group.add(lidarHead, beaconBase, beacon, estop);

  for (const side of [-1, 1]) {
    const plate = decal(labelTexture(id, { width: 192, height: 72, fg: '#1d2433', bg: null, size: 0.7 }), 0.4, 0.15);
    plate.name = 'ID number decal';
    plate.rotation.set(0, side > 0 ? 0 : Math.PI, 0);
    plate.position.set(-0.1, 0.32, side * 0.371);
    const drive = wheel(0.11, 0.07, side > 0 ? 'Drive wheel R' : 'Drive wheel L');
    drive.position.set(0.1, 0.11, side * 0.36);
    const caster = wheel(0.05, 0.04, 'Caster');
    caster.position.set(-0.5, 0.05, side * 0.28);
    group.add(plate, drive, caster);
  }
  const hitch = named(roundedBox(0.2, 0.05, 0.08, PALETTE.steel, { radius: 0.01, kind: 'metal' }), 'Tow hitch');
  hitch.position.set(-0.72, 0.2, 0);
  const pin = named(cylinder(0.015, 0.015, 0.1, PALETTE.metal, 8, { kind: 'metal' }), 'Hitch pin');
  pin.position.set(-0.78, 0.22, 0);
  group.add(hitch, pin);
  return { group, ring, ringMaterial, lidarHead, beaconMaterial };
}

/** Tote cart 1.2 x 0.7 m with corner posts, two decks, two totes (shown with setTotes). Forward +X. */
export function buildCart(index) {
  const group = named(new THREE.Group(), `Cart ${index + 1}`);
  const base = named(roundedBox(1.15, 0.05, 0.68, PALETTE.steel, { radius: 0.015, kind: 'metal' }), 'Cart deck');
  base.position.y = 0.2;
  const top = named(roundedBox(1.15, 0.03, 0.68, PALETTE.steel, { radius: 0.012, kind: 'metal' }), 'Cart top shelf');
  top.position.y = 0.62;
  group.add(base, top);
  for (const [x, z] of [[-0.55, -0.31], [-0.55, 0.31], [0.55, -0.31], [0.55, 0.31]]) {
    const post = named(cylinder(0.018, 0.018, 0.5, PALETTE.accent, 8, { kind: 'paint' }), 'Corner post');
    post.position.set(x, 0.42, z);
    const caster = named(cylinder(0.05, 0.05, 0.035, PALETTE.rubber, 12, { kind: 'rubber' }), 'Cart caster');
    caster.rotation.x = Math.PI / 2;
    caster.position.set(x, 0.05, z);
    const fork = named(roundedBox(0.04, 0.12, 0.05, PALETTE.metal, { radius: 0.008, kind: 'metal' }), 'Caster fork');
    fork.position.set(x, 0.12, z);
    group.add(post, caster, fork);
  }
  const bar = named(roundedBox(0.35, 0.04, 0.05, PALETTE.dark, { radius: 0.01 }), 'Tow bar');
  bar.position.set(0.75, 0.2, 0);
  group.add(bar);
  const totes = [tote(PALETTE.totes[1]), tote(PALETTE.totes[0])];
  totes[0].position.set(-0.28, 0.225, 0);
  totes[1].position.set(0.3, 0.225, 0);
  for (const item of totes) {
    item.visible = false;
    group.add(item);
  }
  return {
    group,
    setTotes(count) {
      totes.forEach((item, i) => { item.visible = i < count; });
    },
  };
}
