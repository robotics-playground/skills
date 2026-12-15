import * as THREE from 'three';
import { box, cylinder, extrude, mesh, roundedBox, textTexture } from '@core/geometry.js';
import { panScrew } from '@core/hardware.js';
import { material, physical } from '@core/materials.js';
import { part } from '@core/part.js';
import { PARTS } from '../data/product.js';

// Part builders for the arm: servos with tabs, horns and labels; bevelled aluminium plates with holes;
// flat servo cables; small labels. Sizes in mm with their source.

export const COLORS = {
  graphite: 0x2a2e35,
  servo: 0x1b1d22,
  aluminium: 0xc4c8cd,
  orange: 0xe2662a,
  olive: 0x6b7a3c,
  rubber: 0x1c1c1c,
  pcb: 0x1d5a3a,
  wireBrown: 0x5a3a22,
  wireRed: 0xb3261e,
  wireOrange: 0xe39b2b,
  ink: 0x1d2433,
};

export const aluminium = () => physical('metal', COLORS.aluminium, { roughness: 0.42, metalness: 0.8 });
export const anodisedOrange = () => physical('metal', COLORS.orange, { roughness: 0.48, metalness: 0.55 });

/** Named part with its PARTS entry: hover label = name, `ref` for the spec tooltip, optional render role. */
export function named(ref, { role, suffix = '' } = {}) {
  const entry = PARTS[ref];
  if (!entry) throw new Error(`No PARTS entry "${ref}"`);
  const group = part(`${entry.name}${suffix}`, {}, { ref });
  group.name = `${ref}${suffix}`;
  if (role) group.userData.renderRole = role;
  return group;
}

/** Orient an object so its local X and Y axes point along world-ish vectors xAxis and yAxis (Z = X × Y). */
export function orient(object, xAxis, yAxis) {
  const x = new THREE.Vector3(...xAxis).normalize();
  const y = new THREE.Vector3(...yAxis).normalize();
  const z = x.clone().cross(y);
  object.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(x, y, z));
  return object;
}

/** Flat label on a face: a plane facing local +Z, `width` x `height` mm, drawn with draw(ctx, w, h). */
export function faceLabel(draw, width, height, pixelsPerMm = 12) {
  const texture = textTexture(draw, Math.round(width * pixelsPerMm), Math.round(height * pixelsPerMm));
  const surface = new THREE.MeshBasicMaterial({ map: texture, transparent: true, toneMapped: false });
  surface.userData.outlineParameters = { visible: false };
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(width, height), surface);
  plane.raycast = () => {};
  plane.userData.renderRole = 'keep';
  return plane;
}

const MONO = '"JetBrains Mono", ui-monospace, monospace';

/** Canvas text helper for labels. */
export function drawText(context, text, x, y, size, { color = '#fff', weight = 700, align = 'left' } = {}) {
  context.fillStyle = color;
  context.font = `${weight} ${size}px ${MONO}`;
  context.textAlign = align;
  context.textBaseline = 'middle';
  context.fillText(text, x, y);
}

/** Stadium outline (rounded ends) from (0, 0) to (length, 0); `ends` radius. */
export function stadium(length, ends, path = new THREE.Shape()) {
  path.absarc(length, 0, ends, -Math.PI / 2, Math.PI / 2, false);
  path.lineTo(0, ends);
  path.absarc(0, 0, ends, Math.PI / 2, (3 * Math.PI) / 2, false);
  path.lineTo(length, -ends);
  return path;
}

const hole = (x, y, r) => {
  const path = new THREE.Path();
  path.absarc(x, y, r, 0, Math.PI * 2, true);
  return path;
};

const slot = (x0, x1, r) => {
  const path = new THREE.Path();
  path.absarc(x0, 0, r, Math.PI / 2, (3 * Math.PI) / 2, false);
  path.lineTo(x1, -r);
  path.absarc(x1, 0, r, -Math.PI / 2, Math.PI / 2, false);
  path.lineTo(x0, r);
  return path;
};

/** Horizontal slot centred at (0, y) with half-length `half` and radius r. */
const slotAt = (y, half, r) => {
  const path = new THREE.Path();
  path.absarc(-half, y, r, Math.PI / 2, (3 * Math.PI) / 2, false);
  path.lineTo(half, y - r);
  path.absarc(half, y, r, -Math.PI / 2, Math.PI / 2, false);
  path.lineTo(-half, y + r);
  return path;
};

/**
 * Link side plate: stadium `length` c/c with end radius, `thickness`, hub holes at both ends, lightening slots.
 * Lies in the XY plane from x = 0 to x = length, centred on z = 0. 2 mm 5052 sheet (decided).
 */
export function linkPlate(key, length, ends, thickness = 2, { slots = 1, hub = 3.2, color } = {}) {
  const shape = stadium(length, ends);
  shape.holes.push(hole(0, 0, hub), hole(length, 0, hub));
  for (const angle of [0, Math.PI / 2, Math.PI, (3 * Math.PI) / 2]) {
    shape.holes.push(hole(Math.cos(angle) * ends * 0.55, Math.sin(angle) * ends * 0.55, 1.6));
    shape.holes.push(hole(length + Math.cos(angle) * ends * 0.55, Math.sin(angle) * ends * 0.55, 1.6));
  }
  const usable = length - ends * 2.6;
  const each = usable / slots;
  for (let index = 0; index < slots; index += 1) {
    const x0 = ends * 1.3 + each * index + 3;
    shape.holes.push(slot(x0 + ends * 0.35, x0 + each - 6 - ends * 0.35, ends * 0.35));
  }
  const plate = extrude(`link:${key}`, shape, thickness, color ?? aluminium(), { bevel: 0.35, curveSegments: 20 });
  plate.position.z = -thickness / 2;
  const holder = new THREE.Group();
  holder.add(plate);
  return holder;
}

/** U-bracket upright: rectangle `width` x `height` with a round top and a pivot hole; XY plane, centred z. */
export function uprightPlate(key, width, height, thickness = 2, pivotHole = 4) {
  const r = width / 2;
  const shape = new THREE.Shape();
  shape.moveTo(-r, 0);
  shape.lineTo(r, 0);
  shape.lineTo(r, height - r);
  shape.absarc(0, height - r, r, 0, Math.PI, false);
  shape.lineTo(-r, 0);
  shape.holes.push(hole(0, height - r, pivotHole), hole(-r * 0.55, 8, 1.6), hole(r * 0.55, 8, 1.6));
  shape.holes.push(slotAt(height * 0.42, r * 0.3, 3.2));
  const plate = extrude(`upright:${key}:${width}:${height}:${pivotHole}`, shape, thickness, aluminium(), { bevel: 0.35 });
  plate.position.z = -thickness / 2;
  const holder = new THREE.Group();
  holder.add(plate);
  return holder;
}

/** Servo case label: model name, torque, stripe. */
function servoLabel(spec, width, height) {
  return faceLabel((context, w, h) => {
    context.fillStyle = '#0f1013';
    context.fillRect(0, 0, w, h);
    context.fillStyle = '#e2662a';
    context.fillRect(0, h * 0.78, w, h * 0.08);
    drawText(context, spec.model, w * 0.06, h * 0.3, h * 0.24);
    drawText(context, `${spec.stallTorque.value} KG·CM  DIGITAL`, w * 0.06, h * 0.58, h * 0.13, { weight: 400, color: '#c9ccd2' });
  }, width, height);
}

/**
 * Hobby servo. Local frame: output shaft along +Y through the origin, case top face at y = 0, case length
 * along +X (shaft near the -X end), width along Z. Returns { group, horn, cablePoint }: `horn` is a separate
 * part to fix to the driven link (it turns with it); `cablePoint` is the cable exit in servo coordinates.
 */
export function servo(spec, ref, { screwSize = spec.body[0] > 30 ? 'M3' : 'M2', hornRef = 'horns' } = {}) {
  const [length, width, height] = spec.body; // (listing)
  const group = named(ref, { role: 'inner' });
  const cx = length / 2 - spec.shaftOffset;
  const caseMaterial = material(COLORS.servo, { kind: 'plastic' });
  const bodyMesh = roundedBox(length, height - 1, width, caseMaterial, { radius: 1.2 });
  bodyMesh.position.set(cx, -height / 2 - 0.5, 0);
  // Top and bottom cap seams
  for (const y of [-6, -height + 5]) {
    const seam = box(length + 0.3, 0.5, width + 0.3, 0x0b0c0e, { edges: false });
    seam.position.set(cx, y, 0);
    group.add(seam);
  }
  // Mounting tabs with holes and screws
  const tabY = -height + spec.tabHeight;
  const tab = roundedBox(spec.tabSpan, 2.5, width, caseMaterial, { radius: 0.6 });
  tab.position.set(cx, tabY, 0);
  group.add(bodyMesh, tab);
  for (const side of [-1, 1]) {
    for (const zSide of [-1, 1]) {
      const x = cx + side * (spec.tabSpan / 2 - 3.2);
      const z = zSide * width * 0.26;
      const screw = panScrew(`${PARTS.armScrews.name}`, { size: screwSize, length: 6 });
      screw.userData.ref = 'armScrews';
      screw.position.set(x, tabY + 1.25, z);
      group.add(screw);
    }
  }
  // Top boss around the spline and the spline itself
  const boss = cylinder(width * 0.32, width * 0.34, 2, caseMaterial, 28);
  boss.position.y = 1;
  const spline = cylinder(width * 0.15, width * 0.15, 3, 0xb9bec6, 20, { kind: 'metal' });
  spline.position.y = 2.5;
  group.add(boss, spline);
  // Label on the +Z side
  const label = servoLabel(spec, length * 0.8, height * 0.42);
  label.position.set(cx, -height * 0.45, width / 2 + 0.05);
  group.add(label);
  // Cable exit at the far end
  const grommet = box(5, 4, 6, 0x111215, { edges: false });
  grommet.position.set(length - spec.shaftOffset + 1.5, -height + 4, 0);
  group.add(grommet);
  const cablePoint = new THREE.Vector3(length - spec.shaftOffset + 4, -height + 4, 0);
  group.userData.pins = { cable: cablePoint };

  // Horn: aluminium disc (25 T) or POM arm
  const horn = named(hornRef, { suffix: '' });
  horn.userData.renderRole = 'shell';
  if (spec.hornKind === 'disc') {
    const disc = cylinder(12.5, 12.5, 2.5, aluminium(), 40);
    disc.position.y = 5.25;
    horn.add(disc);
    for (let index = 0; index < 4; index += 1) {
      const angle = (index * Math.PI) / 2 + Math.PI / 4;
      const screw = panScrew(PARTS.armScrews.name, { size: 'M2', length: 4 });
      screw.userData.ref = 'armScrews';
      screw.position.set(Math.cos(angle) * 8, 6.5, Math.sin(angle) * 8);
      horn.add(screw);
    }
  } else {
    const arm = roundedBox(26, 1.8, 5.5, material(0xf1efe8, { kind: 'plastic' }), { radius: 0.8 });
    arm.position.set(4, 4.9, 0);
    const hub = cylinder(3.5, 3.5, 3, material(0xf1efe8, { kind: 'plastic' }), 20);
    hub.position.y = 4.5;
    horn.add(arm, hub);
  }
  const centre = panScrew(PARTS.armScrews.name, { size: 'M2', length: 4 });
  centre.userData.ref = 'armScrews';
  centre.position.y = spec.hornKind === 'disc' ? 6.5 : 6;
  horn.add(centre);
  return { group, horn, cablePoint };
}

/**
 * Flat 3-wire servo cable (brown / red / orange) through points, conductors side by side along `across`.
 * Returns a group; set `userData.noEdges`. Rebuilt with `updateRibbon(group, points)`.
 */
export function ribbon(points, { across = new THREE.Vector3(0, 0, 1), radius = 0.55, colors = [COLORS.wireBrown, COLORS.wireRed, COLORS.wireOrange] } = {}) {
  const group = named('cables');
  group.userData.noEdges = true;
  group.userData.renderRole = 'inner';
  group.userData.ribbon = { across: across.clone().normalize(), radius, colors };
  updateRibbon(group, points);
  return group;
}

export function updateRibbon(group, points) {
  const { across, radius, colors } = group.userData.ribbon;
  const clean = points.filter((point, index) => index === 0 || point.distanceTo(points[index - 1]) > 0.05);
  if (clean.length < 2) return;
  const curveBase = new THREE.CatmullRomCurve3(clean, false, 'centripetal');
  const segments = Math.max(12, Math.round(curveBase.getLength() / 3));
  colors.forEach((color, index) => {
    const offset = across.clone().multiplyScalar((index - 1) * radius * 2.05);
    const curve = new THREE.CatmullRomCurve3(clean.map((point) => point.clone().add(offset)), false, 'centripetal');
    const geometry = new THREE.TubeGeometry(curve, segments, radius, 6, false);
    let tube = group.children[index];
    if (!tube) {
      tube = mesh(geometry, material(color, { kind: 'rubber' }), { edges: false });
      tube.castShadow = false;
      group.add(tube);
    } else {
      tube.geometry.dispose();
      tube.geometry = geometry;
    }
  });
}

/** Snap clip around a cable run: small plastic block. */
export function cableClip() {
  const clip = roundedBox(5, 4, 8, material(0x2b2e33, { kind: 'plastic' }), { radius: 0.8 });
  return clip;
}

/** Spur gear (simple teeth) in the XY plane, axis along Z, `teeth`, module m, thickness. */
export function spurGear(key, teeth, module, thickness, color) {
  const pitch = (teeth * module) / 2;
  const outer = pitch + module;
  const root = pitch - 1.25 * module;
  const shape = new THREE.Shape();
  const steps = teeth * 4;
  for (let index = 0; index <= steps; index += 1) {
    const angle = (index / steps) * Math.PI * 2;
    const phase = index % 4;
    const radius = phase === 1 || phase === 2 ? outer : root;
    const x = Math.cos(angle) * radius;
    const y = Math.sin(angle) * radius;
    if (index === 0) shape.moveTo(x, y); else shape.lineTo(x, y);
  }
  shape.holes.push(hole(0, 0, 1.5));
  const gear = extrude(`gear:${key}:${teeth}:${module}`, shape, thickness, color, { bevel: 0.15, curveSegments: 4 });
  gear.position.z = -thickness / 2;
  const holder = new THREE.Group();
  holder.add(gear);
  return holder;
}

/** Rounded-rectangle ring (housing walls): outer w x d, wall thickness, height along +Y from y = 0. */
export function housingWalls(width, depth, wall, height, radius, color) {
  const rounded = (w, d, r, path) => {
    path.moveTo(-w / 2 + r, -d / 2);
    path.lineTo(w / 2 - r, -d / 2);
    path.absarc(w / 2 - r, -d / 2 + r, r, -Math.PI / 2, 0, false);
    path.lineTo(w / 2, d / 2 - r);
    path.absarc(w / 2 - r, d / 2 - r, r, 0, Math.PI / 2, false);
    path.lineTo(-w / 2 + r, d / 2);
    path.absarc(-w / 2 + r, d / 2 - r, r, Math.PI / 2, Math.PI, false);
    path.lineTo(-w / 2, -d / 2 + r);
    path.absarc(-w / 2 + r, -d / 2 + r, r, Math.PI, (3 * Math.PI) / 2, false);
    return path;
  };
  const shape = rounded(width, depth, radius, new THREE.Shape());
  const inner = rounded(width - wall * 2, depth - wall * 2, Math.max(1, radius - wall), new THREE.Path());
  shape.holes.push(inner);
  const walls = extrude(`walls:${width}:${depth}:${wall}:${height}`, shape, height, color, { bevel: 0, curveSegments: 10 });
  walls.rotation.x = -Math.PI / 2; // extrude +Z becomes +Y
  return { walls, rounded };
}

/** Lid with a round opening: rounded rect w x d, thickness t, hole radius; top face at y = t. */
export function lidPlate(width, depth, thickness, radius, holeRadius, color, rounded) {
  const shape = rounded(width, depth, radius, new THREE.Shape());
  shape.holes.push(hole(0, 0, holeRadius));
  const lid = extrude(`lid:${width}:${depth}:${thickness}:${holeRadius}`, shape, thickness, color, { bevel: 0.8, curveSegments: 16 });
  lid.rotation.x = -Math.PI / 2;
  return lid;
}

