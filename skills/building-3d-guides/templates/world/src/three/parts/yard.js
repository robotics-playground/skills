// Outside the buildings: ground, the tugger road with markings, round low-poly trees, bushes, fences, lamps.
// All repeated props are instanced; `decor` lists the meshes whose density drops in low quality.
import * as THREE from 'three';
import { cachedGeometry, cylinder, roundedBox } from '@core/geometry.js';
import { instanced } from '@core/instancing.js';
import { material } from '@core/materials.js';
import { createRandom } from '@core/seededRandom.js';
import { PALETTE } from '../palette.js';
import { markMaterial } from './building.js';

const flat = (w, d) => cachedGeometry(`flat:unit:${w}:${d}`, () => new THREE.PlaneGeometry(w, d).rotateX(-Math.PI / 2));
const box = (w, h, d) => cachedGeometry(`box:${w}:${h}:${d}`, () => new THREE.BoxGeometry(w, h, d));

const inside = (x, z, r, pad = 0) => x > r.x0 - pad && x < r.x1 + pad && z > r.z0 - pad && z < r.z1 + pad;

/**
 * Yard around the sites. `rects` = site slab rectangles, `roadRect` = the tugger road. Returns { group, decor, bounds }.
 */
export function buildYard(world, rects, roadRect) {
  const group = new THREE.Group();
  group.name = 'Yard';
  const all = [...rects, roadRect];
  const bounds = {
    x0: Math.min(...all.map((r) => r.x0)) - 9, x1: Math.max(...all.map((r) => r.x1)) + 9,
    z0: Math.min(...all.map((r) => r.z0)) - 8, z1: Math.max(...all.map((r) => r.z1)) + 12,
  };

  const ground = new THREE.Mesh(flat(1, 1), material(PALETTE.ground, { kind: 'matte' }));
  ground.name = 'Ground';
  ground.scale.set(400, 1, 300);
  ground.position.set((bounds.x0 + bounds.x1) / 2, -0.08, (bounds.z0 + bounds.z1) / 2);
  ground.receiveShadow = true;
  ground.raycast = () => {};
  ground.visible = PALETTE.groundVisible;
  group.add(ground);

  // Tugger road between the sites plus the perimeter road in front of them.
  const perimeter = { x0: bounds.x0 + 2, x1: bounds.x1 - 2, z0: bounds.z1 - 8.5, z1: bounds.z1 - 4.5 };
  const roads = [roadRect, perimeter];
  for (const r of roads) {
    const surface = new THREE.Mesh(flat(1, 1), material(PALETTE.road, { kind: 'matte' }));
    surface.name = 'Road';
    surface.scale.set(r.x1 - r.x0, 1, r.z1 - r.z0);
    surface.position.set((r.x0 + r.x1) / 2, -0.07, (r.z0 + r.z1) / 2);
    surface.receiveShadow = true;
    surface.raycast = () => {};
    group.add(surface);
  }
  const dashes = [];
  for (const r of roads) {
    const z = (r.z0 + r.z1) / 2;
    for (let x = r.x0 + 0.6; x < r.x1 - 0.6; x += 1.6) dashes.push({ position: [x, -0.065, z], scale: [0.8, 1, 0.1] });
  }
  // Zebra crossings at both site doors.
  for (const x of [roadRect.x0 + 0.9, roadRect.x1 - 0.9]) {
    for (let z = roadRect.z0 + 0.3; z < roadRect.z1 - 0.2; z += 0.55) dashes.push({ position: [x, -0.064, z], scale: [1.2, 1, 0.28] });
  }
  const dashMesh = instanced(flat(1, 1), markMaterial(PALETTE.laneMark), dashes, { shadows: false });
  dashMesh.name = 'Road markings';
  group.add(dashMesh);

  // Trees and bushes: seeded placement outside slabs and roads; nearest to the sites first (kept in low quality).
  const random = createRandom('fleet-floor-yard');
  const trees = [];
  const bushes = [];
  const blocked = (x, z, pad) => all.some((r) => inside(x, z, r, pad)) || inside(x, z, perimeter, 0.8);
  for (let tries = 0; trees.length < 90 && tries < 4000; tries += 1) {
    const x = bounds.x0 + random.next() * (bounds.x1 - bounds.x0);
    const z = bounds.z0 + random.next() * (bounds.z1 - bounds.z0 + 6);
    if (blocked(x, z, 1.8) || trees.some((tree) => Math.hypot(tree.x - x, tree.z - z) < 2.2)) continue;
    trees.push({ x, z, s: 0.8 + random.next() * 0.6, c: random.pick(PALETTE.leaves) });
  }
  for (let tries = 0; bushes.length < 70 && tries < 3000; tries += 1) {
    const r = random.pick(rects);
    const side = random.int(3);
    const x = side === 0 ? r.x0 - 0.9 : side === 1 ? r.x1 + 0.9 : r.x0 + random.next() * (r.x1 - r.x0);
    const z = side === 2 ? r.z0 - 1.0 : r.z0 + random.next() * (r.z1 - r.z0);
    if (all.some((rect) => inside(x, z, rect, 0.3))) continue;
    bushes.push({ x, z, s: 0.35 + random.next() * 0.3, c: random.pick(PALETTE.leaves) });
  }
  const center = { x: (bounds.x0 + bounds.x1) / 2, z: (bounds.z0 + bounds.z1) / 2 };
  trees.sort((a, b) => Math.hypot(a.x - center.x, a.z - center.z) - Math.hypot(b.x - center.x, b.z - center.z));
  const trunks = instanced(cachedGeometry('trunk', () => new THREE.CylinderGeometry(0.09, 0.13, 1, 8)), material(PALETTE.trunk, { kind: 'matte' }),
    trees.map((tree) => ({ position: [tree.x, 0.5 * tree.s, tree.z], scale: [tree.s, tree.s, tree.s] })));
  trunks.name = 'Tree trunks';
  const crowns = instanced(cachedGeometry('crown', () => new THREE.IcosahedronGeometry(0.85, 1)), material(0xffffff, { kind: 'matte' }),
    trees.map((tree) => ({ position: [tree.x, 1.55 * tree.s, tree.z], scale: [tree.s, tree.s * 1.05, tree.s], color: tree.c })));
  crowns.name = 'Tree crowns';
  const bushMesh = instanced(cachedGeometry('bush', () => new THREE.IcosahedronGeometry(1, 1)), material(0xffffff, { kind: 'matte' }),
    bushes.map((bush) => ({ position: [bush.x, bush.s * 0.6, bush.z], scale: [bush.s * 1.3, bush.s, bush.s * 1.3], color: bush.c })));
  bushMesh.name = 'Bushes';
  group.add(trunks, crowns, bushMesh);

  // Fence around the whole site, with gates where the perimeter road leaves.
  const fence = { x0: bounds.x0 + 0.5, x1: bounds.x1 - 0.5, z0: bounds.z0 + 1, z1: perimeter.z0 - 1.2 };
  const posts = [];
  const rails = [];
  const segment = (ax, az, bx, bz) => {
    const length = Math.hypot(bx - ax, bz - az);
    const steps = Math.max(1, Math.round(length / 2.4));
    const angle = -Math.atan2(bz - az, bx - ax);
    for (let i = 0; i <= steps; i += 1) posts.push({ position: [ax + ((bx - ax) * i) / steps, 0.6, az + ((bz - az) * i) / steps] });
    for (const y of [0.45, 0.95]) rails.push({ position: [(ax + bx) / 2, y, (az + bz) / 2], rotationY: angle, scale: [length, 1, 1] });
  };
  segment(fence.x0, fence.z0, fence.x1, fence.z0);
  segment(fence.x0, fence.z0, fence.x0, fence.z1);
  segment(fence.x1, fence.z0, fence.x1, fence.z1);
  const gateHalf = 3;
  const mid = (fence.x0 + fence.x1) / 2;
  segment(fence.x0, fence.z1, mid - gateHalf, fence.z1);
  segment(mid + gateHalf, fence.z1, fence.x1, fence.z1);
  const postMesh = instanced(box(0.08, 1.2, 0.08), material(PALETTE.fence, { kind: 'paint' }), posts);
  postMesh.name = 'Fence posts';
  const railMesh = instanced(box(1, 0.05, 0.03), material(PALETTE.fence, { kind: 'paint' }), rails, { shadows: false });
  railMesh.name = 'Fence rails';
  group.add(postMesh, railMesh);
  for (const side of [-1, 1]) {
    const gatePost = roundedBox(0.25, 1.6, 0.25, PALETTE.accent, { radius: 0.04, kind: 'paint' });
    gatePost.name = 'Gate post';
    gatePost.position.set(mid + side * gateHalf, 0.8, fence.z1);
    group.add(gatePost);
  }
  const barrier = roundedBox(2.8, 0.08, 0.08, PALETTE.red, { radius: 0.03, kind: 'paint' });
  barrier.name = 'Gate barrier';
  barrier.position.set(mid - gateHalf + 1.5, 1.1, fence.z1);
  barrier.rotation.z = 0.9;
  group.add(barrier);

  // Lamp posts along the tugger road.
  const lampPlaces = [];
  for (let x = roadRect.x0 + 2.5; x < roadRect.x1 - 1; x += 5) lampPlaces.push({ position: [x, 0, roadRect.z0 - 0.5] });
  const poles = instanced(box(0.1, 4, 0.1), material(PALETTE.steel, { kind: 'paint' }), lampPlaces.map((p) => ({ position: [p.position[0], 2, p.position[2]] })));
  poles.name = 'Lamp poles';
  const heads = instanced(box(0.6, 0.12, 0.25), material(PALETTE.dark, { kind: 'paint' }), lampPlaces.map((p) => ({ position: [p.position[0], 4, p.position[2] + 0.2] })));
  heads.name = 'Lamp heads';
  group.add(poles, heads);

  // Supplier pallets waiting outside Parts Store B (cartons on wooden pallets).
  const pallets = [];
  const cartons = [];
  const store = rects[rects.length - 1];
  for (let i = 0; i < 6; i += 1) {
    const x = store.x0 + 3 + i * 1.6;
    const z = store.z1 + 1.8;
    pallets.push({ position: [x, 0.07, z] });
    for (let k = 0; k < 4 + (i % 3); k += 1) cartons.push({ position: [x - 0.3 + (k % 2) * 0.6, 0.32 + Math.floor(k / 4) * 0.42 + 0.0, z - 0.2 + (Math.floor(k / 2) % 2) * 0.4] });
  }
  const palletMesh = instanced(box(1.2, 0.14, 1.0), material(0xc79a6b, { kind: 'wood' }), pallets);
  palletMesh.name = 'Pallets';
  const cartonMesh = instanced(box(0.56, 0.4, 0.38), material(PALETTE.cardboard, { kind: 'matte' }), cartons);
  cartonMesh.name = 'Cartons';
  group.add(palletMesh, cartonMesh);

  // A bench and a bike shelter near the gate, for scale.
  const shelter = roundedBox(3, 0.08, 1.4, PALETTE.accent, { radius: 0.03, kind: 'paint' });
  shelter.name = 'Bike shelter roof';
  shelter.position.set(mid + 7, 2.2, fence.z1 - 1.5);
  const shelterPost = cylinder(0.05, 0.05, 2.2, PALETTE.steel, 8, { kind: 'metal' });
  shelterPost.name = 'Shelter post';
  shelterPost.position.set(mid + 5.6, 1.1, fence.z1 - 1.5);
  const shelterPost2 = shelterPost.clone();
  shelterPost2.position.x = mid + 8.4;
  group.add(shelter, shelterPost, shelterPost2);

  return { group, bounds, decor: [trunks, crowns, bushMesh, cartonMesh] };
}
