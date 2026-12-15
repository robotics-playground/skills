import * as THREE from 'three';
import { box, cylinder, lathe, mesh, roundedBox, textTexture } from '@core/geometry.js';
import { material, physical } from '@core/materials.js';
import { part } from '@core/part.js';
import { WORKCELL } from '../data/product.js';
import { toThree } from './frames.js';
import { COLORS } from './parts.js';

// Context props at true scale: bench, self-healing cutting mat (grid, ruler, place marks), parts tray, blocks,
// a screwdriver, a hex key and a mug. Plus the IK target gizmo. Robot frame converted with toThree().

const MAT = { width: 600, depth: 420, centerX: 150 }; // A2 mat (listing)
const MONO = '"JetBrains Mono", ui-monospace, monospace';

function prop(label, object, role = 'prop') {
  const group = part(label);
  group.userData.renderRole = role;
  group.add(object);
  return group;
}

/** Default bench and mat colours (drawing sheet); a theme passes its own (src/theme.js `scene`). */
const DEFAULT_LOOK = {
  bench: 0xd8c09a,
  mat: { color: '#46553a', edge: 0x3b4831, line: 'rgba(214,224,190,0.16)', major: 'rgba(214,224,190,0.42)', text: 'rgba(232,238,214,0.85)', mark: 'rgba(244,240,226,0.9)' },
};

/** Mat texture: grid every 10 mm, ruler numbers, tray outline and place marks (2 px per mm). */
function matTexture(colors = DEFAULT_LOOK.mat) {
  const scale = 2;
  return textTexture((context, width, height) => {
    context.fillStyle = colors.color;
    context.fillRect(0, 0, width, height);
    const toPx = (x, z) => [(x - (MAT.centerX - MAT.width / 2)) * scale, (z + MAT.depth / 2) * scale];
    for (let mm = 0; mm <= MAT.width; mm += 10) {
      context.strokeStyle = mm % 50 === 0 ? colors.major : colors.line;
      context.lineWidth = mm % 50 === 0 ? 1.6 : 1;
      context.beginPath(); context.moveTo(mm * scale, 0); context.lineTo(mm * scale, height); context.stroke();
    }
    for (let mm = 0; mm <= MAT.depth; mm += 10) {
      context.strokeStyle = mm % 50 === 0 ? colors.major : colors.line;
      context.lineWidth = mm % 50 === 0 ? 1.6 : 1;
      context.beginPath(); context.moveTo(0, mm * scale); context.lineTo(width, mm * scale); context.stroke();
    }
    context.fillStyle = colors.text;
    context.font = `500 ${9 * scale}px ${MONO}`;
    for (let mm = 50; mm < MAT.width; mm += 50) context.fillText(String(mm), mm * scale + 4, 12 * scale);
    for (let mm = 50; mm < MAT.depth; mm += 50) context.fillText(String(mm), 4, mm * scale - 4);
    // Place marks P1..P3 (robot frame -> three -> px)
    context.strokeStyle = colors.mark;
    context.fillStyle = colors.mark;
    context.lineWidth = 2;
    WORKCELL.places.forEach(([x, y], index) => {
      const [px, py] = toPx(x, -y);
      const half = (WORKCELL.block.size / 2 + 3) * scale;
      context.setLineDash([6, 5]);
      context.strokeRect(px - half, py - half, half * 2, half * 2);
      context.setLineDash([]);
      context.beginPath(); context.moveTo(px - 6, py); context.lineTo(px + 6, py); context.moveTo(px, py - 6); context.lineTo(px, py + 6); context.stroke();
      context.fillText(`P${index + 1}`, px + half + 6, py + 6);
    });
    context.font = `600 ${8 * scale}px ${MONO}`;
    context.fillText('SELF-HEALING · A2 · 600×420 · 10 MM GRID', 16 * scale, height - 10 * scale);
  }, MAT.width * scale, MAT.depth * scale);
}

/** Give a mesh another own (shaded) material; render modes and selection put it on when they restore. */
function swapShaded(mesh, next) {
  const own = mesh.userData.shadedMaterial ?? mesh.material;
  if (mesh.material === own) mesh.material = next;
  if (mesh.userData.shadedMaterial) mesh.userData.shadedMaterial = next;
}

/**
 * Bench + mat + tray + props in the colours of `look` ({ bench, mat }). Returns { group, surfaces: [meshes that
 * accept a click target], setLook(look) } — setLook recolours bench and mat in place (theme switch).
 */
export function buildWorkcell(look = DEFAULT_LOOK) {
  const group = new THREE.Group();
  group.name = 'workcell';
  const surfaces = [];

  const benchTop = roundedBox(820, 30, 560, material(look.bench, { kind: 'wood' }), { radius: 2 });
  benchTop.position.set(110, -17, 0);
  benchTop.userData.surface = true;
  const bench = new THREE.Group();
  bench.userData.renderRole = 'prop';
  bench.add(benchTop);
  group.add(bench);
  surfaces.push(benchTop);

  const texture = matTexture(look.mat);
  const matSurface = new THREE.MeshPhysicalMaterial({ map: texture, roughness: 0.85 });
  const edge = material(look.mat.edge, { kind: 'matte' });
  const mat = mesh(new THREE.BoxGeometry(MAT.width, 2, MAT.depth), matSurface);
  mat.material = [edge, edge, matSurface, edge, edge, edge]; // box faces: +x -x +y -y +z -z
  mat.position.set(MAT.centerX, -1, 0);
  mat.userData.surface = true;
  const matGroup = new THREE.Group();
  matGroup.userData.renderRole = 'prop';
  matGroup.add(mat);
  group.add(matGroup);
  surfaces.push(mat);

  // Parts tray (robot frame centre -> three)
  const { center, size, floor } = WORKCELL.tray;
  const trayCenter = toThree(center[0], center[1], 0);
  const trayMaterial = material(0x8f969c, { kind: 'plastic' });
  const tray = new THREE.Group();
  const [tx, ty, tz] = size; // robot x, robot y, height
  const trayFloor = roundedBox(tx, floor, ty, trayMaterial, { radius: 0.8 });
  trayFloor.position.y = floor / 2;
  tray.add(trayFloor);
  for (const side of [-1, 1]) {
    const wallX = roundedBox(2, tz, ty, trayMaterial, { radius: 0.6 });
    wallX.position.set(side * (tx / 2 - 1), tz / 2, 0);
    const wallZ = roundedBox(tx, tz, 2, trayMaterial, { radius: 0.6 });
    wallZ.position.set(0, tz / 2, side * (ty / 2 - 1));
    tray.add(wallX, wallZ);
  }
  for (const z of [-25, 25]) {
    const divider = box(tx - 4, 8, 1.4, trayMaterial);
    divider.position.set(0, 4 + floor, z);
    tray.add(divider);
  }
  tray.position.copy(trayCenter);
  group.add(prop('PARTS TRAY · 70×150 · PP', tray));

  // Screwdriver, hex key, mug: scale references
  const driver = new THREE.Group();
  const handle = lathe('driver-handle', [[0, 0], [5.5, 0], [6.5, 6], [6.5, 70], [5, 80], [3, 84], [0, 84]], material(COLORS.orange, { kind: 'plastic' }), { segments: 18 });
  const shaft = cylinder(1.5, 1.5, 75, 0xb9bec6, 12, { kind: 'metal' });
  shaft.position.y = 84 + 37.5;
  driver.add(handle, shaft);
  driver.rotation.set(0, 0.5, Math.PI / 2);
  driver.position.set(380, 6.6, -150);
  group.add(prop('SCREWDRIVER PH1 · 160 MM', driver));

  const hexKey = new THREE.Group();
  const longLeg = cylinder(1.25, 1.25, 70, 0x2d3036, 6, { kind: 'metal' });
  longLeg.rotation.z = Math.PI / 2;
  longLeg.position.x = 35;
  const shortLeg = cylinder(1.25, 1.25, 22, 0x2d3036, 6, { kind: 'metal' });
  shortLeg.position.y = 11;
  hexKey.add(longLeg, shortLeg);
  hexKey.rotation.set(-Math.PI / 2, 0, -0.4);
  hexKey.position.set(340, 1.3, 170);
  group.add(prop('HEX KEY 2.5 MM', hexKey));

  const mug = new THREE.Group();
  const cup = lathe('mug', [[0, 0], [38, 0], [41, 2], [41, 95], [38, 95], [38, 6], [0, 6]], material(0xf1ede4, { kind: 'ceramic' }), { segments: 40 });
  const handleRing = mesh(new THREE.TorusGeometry(18, 4.5, 10, 24, Math.PI * 1.1), material(0xf1ede4, { kind: 'ceramic' }));
  handleRing.rotation.z = -Math.PI * 0.55;
  handleRing.position.set(-41, 50, 0);
  const coffee = cylinder(37.5, 37.5, 1, 0x3b2416, 32, { kind: 'plastic' });
  coffee.position.y = 82;
  mug.add(cup, handleRing, coffee);
  mug.position.set(-205, -2, 205);
  group.add(prop('MUG Ø82 · 330 ML', mug));

  return {
    group,
    surfaces,
    setLook(next) {
      swapShaded(benchTop, material(next.bench, { kind: 'wood' }));
      matSurface.map.dispose();
      matSurface.map = matTexture(next.mat);
      matSurface.needsUpdate = true;
      const side = material(next.mat.edge, { kind: 'matte' });
      swapShaded(mat, [side, side, matSurface, side, side, side]);
    },
  };
}

/** One block per sim block. `update(blocks)` places them from the robot-frame state. */
export function buildBlocks() {
  const group = new THREE.Group();
  group.name = 'blocks';
  const size = WORKCELL.block.size;
  const meshes = new Map();
  for (const block of WORKCELL.blocks) {
    const holder = part(`BLOCK ${block.id} · ${size} MM BEECH · ${WORKCELL.block.mass} G`);
    holder.userData.renderRole = 'prop';
    const cube = roundedBox(size, size, size, physical('wood', block.color, { roughness: 0.6 }), { radius: 1.5 });
    holder.add(cube);
    group.add(holder);
    meshes.set(block.id, holder);
  }
  return {
    group,
    update(blocks) {
      for (const block of blocks) {
        const holder = meshes.get(block.id);
        holder.position.copy(toThree(block.x, block.y, block.z));
        holder.rotation.y = THREE.MathUtils.degToRad(block.yaw ?? 0);
      }
    },
  };
}

/** IK target gizmo: ring + dot at the target, dashed drop line, bench reticle. Drag handle on `handle`. */
export function buildGizmo() {
  const group = new THREE.Group();
  group.name = 'target-gizmo';
  group.userData.renderRole = 'keep';
  group.userData.noEdges = true;
  const ok = new THREE.MeshBasicMaterial({ color: COLORS.orange, toneMapped: false, depthTest: false, transparent: true });
  const ring = new THREE.Mesh(new THREE.TorusGeometry(11, 0.9, 8, 48), ok);
  ring.rotation.x = Math.PI / 2;
  const dot = new THREE.Mesh(new THREE.SphereGeometry(2.6, 16, 12), ok);
  const cross = new THREE.Group();
  for (const angle of [0, Math.PI / 2]) {
    const bar = new THREE.Mesh(new THREE.BoxGeometry(30, 0.6, 0.6), ok);
    bar.rotation.y = angle;
    cross.add(bar);
  }
  const head = new THREE.Group();
  head.add(ring, dot, cross);
  for (const object of [ring, dot, ...cross.children]) object.renderOrder = 10;
  const dropGeometry = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, -1, 0)]);
  const drop = new THREE.Line(dropGeometry, new THREE.LineDashedMaterial({ color: COLORS.ink, dashSize: 4, gapSize: 3, transparent: true, opacity: 0.7 }));
  drop.computeLineDistances();
  const reticle = new THREE.Mesh(new THREE.RingGeometry(5, 6.4, 32), new THREE.MeshBasicMaterial({ color: COLORS.ink, toneMapped: false, transparent: true, opacity: 0.7 }));
  reticle.rotation.x = -Math.PI / 2;
  const handle = new THREE.Mesh(new THREE.SphereGeometry(16, 12, 8), new THREE.MeshBasicMaterial({ visible: false }));
  group.add(head, drop, reticle, handle);
  for (const object of [ring, dot, drop, reticle, ...cross.children]) object.raycast = () => {};

  return {
    group,
    handle,
    /** Ink of the drop line and the bench reticle (theme). */
    setInk(color) {
      drop.material.color.setHex(color);
      reticle.material.color.setHex(color);
    },
    /** Place at a robot-frame point; `reachable` false paints it ink and crosses it out. */
    set(point, reachable) {
      const at = toThree(point.x, point.y, point.z);
      head.position.copy(at);
      handle.position.copy(at);
      drop.position.copy(at);
      dropGeometry.attributes.position.setXYZ(1, 0, -Math.max(0.01, at.y), 0);
      dropGeometry.attributes.position.needsUpdate = true;
      dropGeometry.computeBoundingSphere();
      drop.computeLineDistances();
      reticle.position.set(at.x, 0.3, at.z);
      ok.color.setHex(reachable ? COLORS.orange : 0xb3261e);
      cross.rotation.y = reachable ? 0 : Math.PI / 4;
    },
  };
}
