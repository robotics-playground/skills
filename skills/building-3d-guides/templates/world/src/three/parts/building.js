// One site: floor slab, lanes with markings from the map, yellow bays, cut-away building shell. Units: m.
import * as THREE from 'three';
import { cachedGeometry, decal, roundedBox } from '@core/geometry.js';
import { instanced } from '@core/instancing.js';
import { glow, material } from '@core/materials.js';
import { charAt } from '../../sim/grid.js';
import { PALETTE } from '../palette.js';
import { labelTexture } from './facilities.js';

const LANE = new Set(['>', '<', 'v', '^', '+']);
const DIRS = { '>': [1, 0], '<': [-1, 0], v: [0, 1], '^': [0, -1] };
const flat = (key, w, d) => cachedGeometry(`flat:${key}:${w}:${d}`, () => new THREE.PlaneGeometry(w, d).rotateX(-Math.PI / 2));
const box = (w, h, d) => cachedGeometry(`box:${w}:${h}:${d}`, () => new THREE.BoxGeometry(w, h, d));
const chevron = () => cachedGeometry('chevron', () => {
  const shape = new THREE.Shape();
  shape.moveTo(0.22, 0);
  shape.lineTo(-0.1, 0.2);
  shape.lineTo(-0.1, 0.1);
  shape.lineTo(0.06, 0);
  shape.lineTo(-0.1, -0.1);
  shape.lineTo(-0.1, -0.2);
  shape.closePath();
  return new THREE.ShapeGeometry(shape).rotateX(-Math.PI / 2);
});

/** World rectangle of a site's slab: { x0, x1, z0, z1 } with a margin around the map cells. */
export function siteRect(site, cell, margin = 0.7) {
  return {
    x0: (site.cols[0] - 0.5) * cell - margin, x1: (site.cols[1] + 0.5) * cell + margin,
    z0: (site.rows[0] - 0.5) * cell - margin, z1: (site.rows[1] + 0.5) * cell + margin,
  };
}

/** Floor marking material: unlit (glowing) when the palette asks for it, else matte paint. */
export const markMaterial = (color) => (PALETTE.glow ? glow(color) : material(color, { kind: 'matte' }));

/** Thin yellow outline (instanced bars) around rectangles [{ x0, x1, z0, z1 }]. */
function outlines(rects, color, width = 0.06) {
  const bars = [];
  for (const { x0, x1, z0, z1 } of rects) {
    const w = x1 - x0;
    const d = z1 - z0;
    bars.push({ position: [(x0 + x1) / 2, 0.006, z0], scale: [w, 1, width] }, { position: [(x0 + x1) / 2, 0.006, z1], scale: [w, 1, width] });
    bars.push({ position: [x0, 0.006, (z0 + z1) / 2], scale: [width, 1, d] }, { position: [x1, 0.006, (z0 + z1) / 2], scale: [width, 1, d] });
  }
  const mesh = instanced(flat('unit', 1, 1), markMaterial(color), bars, { shadows: false });
  mesh.name = 'Bay outlines';
  return mesh;
}

function zoneRect(zone, cell, inset = 0.08) {
  return {
    x0: (zone.at[0] - 0.5) * cell + inset, x1: (zone.at[0] + zone.size[0] - 0.5) * cell - inset,
    z0: (zone.at[1] - 0.5) * cell + inset, z1: (zone.at[1] + zone.size[1] - 0.5) * cell - inset,
  };
}

/**
 * Floor, markings and building of one site. The slab is the clickable site (userData.entityId 'site:<id>').
 * Returns { group, slab, rect }.
 */
export function buildSite(world, site) {
  const { CELL: cell, model } = world;
  const map = model.MAP;
  const group = new THREE.Group();
  group.name = site.name;
  const rect = siteRect(site, cell);
  const width = rect.x1 - rect.x0;
  const depth = rect.z1 - rect.z0;
  const cx = (rect.x0 + rect.x1) / 2;
  const cz = (rect.z0 + rect.z1) / 2;

  const slab = roundedBox(width, 0.12, depth, PALETTE.slab, { radius: 0.05, kind: 'matte' });
  slab.name = `${site.name} floor`;
  slab.position.set(cx, -0.06, cz);
  slab.castShadow = false;
  slab.userData.entityId = `site:${site.id}`;
  slab.userData.label = site.name;
  group.add(slab);

  // Lanes: tiles, edge lines, centre dashes, direction chevrons.
  const tiles = [];
  const edges = [];
  const dashes = [];
  const arrows = [];
  for (let row = site.rows[0]; row <= site.rows[1]; row += 1) {
    for (let col = site.cols[0]; col <= site.cols[1]; col += 1) {
      const char = charAt(map, col, row);
      if (!LANE.has(char)) continue;
      const x = col * cell;
      const z = row * cell;
      tiles.push({ position: [x, 0.002, z] });
      for (const [dc, dr] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
        if (LANE.has(charAt(map, col + dc, row + dr))) continue;
        edges.push({ position: [x + (dc * cell) / 2 - dc * 0.07, 0.004, z + (dr * cell) / 2 - dr * 0.07], scale: dc ? [0.05, 1, cell] : [cell, 1, 0.05] });
      }
      const dir = DIRS[char];
      if (!dir) continue;
      for (const offset of [-0.4, 0.4]) dashes.push({ position: [x + dir[0] * offset, 0.004, z + dir[1] * offset], scale: dir[0] ? [0.42, 1, 0.06] : [0.06, 1, 0.42] });
      if ((col + row) % 3 === 0) arrows.push({ position: [x, 0.005, z], rotationY: -Math.atan2(dir[1], dir[0]) });
    }
  }
  const laneMesh = instanced(flat('tile', cell, cell), material(PALETTE.lane, { kind: 'matte' }), tiles, { shadows: false });
  laneMesh.name = 'Lanes';
  const edgeMesh = instanced(flat('unit', 1, 1), markMaterial(PALETTE.laneMark), edges, { shadows: false });
  edgeMesh.name = 'Lane edge lines';
  const dashMesh = instanced(flat('unit', 1, 1), markMaterial(PALETTE.laneMark), dashes, { shadows: false });
  dashMesh.name = 'Lane dashes';
  const arrowMesh = instanced(chevron(), markMaterial(PALETTE.arrow), arrows, { shadows: false });
  arrowMesh.name = 'Lane direction arrows';
  group.add(laneMesh, edgeMesh, dashMesh, arrowMesh);

  // Yellow bays: staging, chargers, parking, station drop points; parking numbers on the floor.
  const zones = world.ZONES.filter((zone) => zone.site === site.id);
  const bayRects = zones.filter((zone) => ['staging', 'charger', 'home'].includes(zone.kind) && zone.id[0] !== 'Y').map((zone) => zoneRect(zone, cell));
  for (const zone of zones.filter((candidate) => candidate.kind === 'station' || candidate.kind === 'staging')) {
    const [col, row] = zone.access;
    bayRects.push({ x0: col * cell - 0.62, x1: col * cell + 0.62, z0: row * cell - 0.5, z1: row * cell + 0.5 });
  }
  group.add(outlines(bayRects, PALETTE.bay));
  for (const zone of zones.filter((candidate) => candidate.kind === 'home')) {
    const mark = decal(labelTexture(`P${zone.id.slice(-1)}`, { width: 128, height: 128, fg: PALETTE.parkMark, bg: null, size: 0.5 }), 0.7, 0.7);
    mark.position.set(zone.at[0] * cell, 0.007, zone.at[1] * cell);
    group.add(mark);
  }

  // Building shell: back wall with windows and sign, low side walls, steel columns and roof trusses (roof cut away).
  const wallHeight = 4.2;
  const back = roundedBox(width, wallHeight, 0.25, PALETTE.wall, { radius: 0.05, kind: 'matte' });
  back.name = 'Back wall';
  back.position.set(cx, wallHeight / 2, rect.z0 - 0.15);
  const band = roundedBox(width + 0.1, 0.5, 0.3, PALETTE.accent, { radius: 0.05, kind: 'paint' });
  band.name = 'Wall band';
  band.position.set(cx, wallHeight + 0.2, rect.z0 - 0.15);
  group.add(back, band);
  const windows = [];
  for (let x = rect.x0 + 2; x < rect.x1 - 1.5; x += 3) windows.push({ position: [x, 3.1, rect.z0 - 0.01] });
  const windowMesh = instanced(box(2.2, 0.9, 0.06), PALETTE.glow ? glow(PALETTE.glass) : material(PALETTE.glass, { kind: 'ceramic' }), windows, { shadows: false });
  windowMesh.name = 'Clerestory windows';
  group.add(windowMesh);
  const sign = decal(labelTexture(site.name.toUpperCase(), { width: 1024, height: 128, fg: PALETTE.signFg, bg: PALETTE.signBg, size: 0.5, radius: 20 }), 8, 1);
  sign.name = 'Site sign';
  sign.rotation.set(0, 0, 0);
  sign.position.set(rect.x0 + 6, 1.9, rect.z0 - 0.02 + 0.01);
  group.add(sign);

  const road = model.MAP.findIndex((line) => line.includes('='));
  const sideWalls = [];
  for (const [x, side] of [[rect.x0 - 0.12, 'west'], [rect.x1 + 0.12, 'east']]) {
    // Leave a door for the tugger road on the side that faces the yard.
    const opensHere = (site.id === 'A' && side === 'east') || (site.id === 'B' && side === 'west');
    const doorZ0 = (road - 0.6) * cell;
    const doorZ1 = (road + 1.6) * cell;
    const spans = opensHere ? [[rect.z0, doorZ0], [doorZ1, rect.z1]] : [[rect.z0, rect.z1]];
    for (const [z0, z1] of spans) sideWalls.push({ position: [x, 0.6, (z0 + z1) / 2], scale: [0.2, 1.2, z1 - z0] });
    if (opensHere) {
      const frame = roundedBox(0.3, 0.3, doorZ1 - doorZ0 + 0.4, PALETTE.accent, { radius: 0.04, kind: 'paint' });
      frame.name = 'Door header';
      frame.position.set(x, 3.2, (doorZ0 + doorZ1) / 2);
      group.add(frame);
      for (const z of [doorZ0, doorZ1]) {
        const jamb = roundedBox(0.3, 3.2, 0.3, PALETTE.accent, { radius: 0.04, kind: 'paint' });
        jamb.name = 'Door jamb';
        jamb.position.set(x, 1.6, z);
        group.add(jamb);
      }
    }
  }
  const sideMesh = instanced(box(1, 1, 1), material(PALETTE.wall, { kind: 'matte' }), sideWalls);
  sideMesh.name = 'Side walls';
  const curb = roundedBox(width, 0.25, 0.2, PALETTE.wallTrim, { radius: 0.04, kind: 'matte' });
  curb.name = 'Front curb';
  curb.position.set(cx, 0.12, rect.z1 + 0.1);
  group.add(sideMesh, curb);

  const columns = [];
  const trusses = [];
  // Cut-away: columns and trusses only over the back half, so the floor stays in view.
  const trussDepth = depth * 0.45;
  for (let x = rect.x0 + 0.2; x <= rect.x1 - 0.1; x += (width - 0.4) / 5) {
    columns.push({ position: [x, 2.6, rect.z0 + 0.1] });
    trusses.push({ position: [x, 5.25, rect.z0 + trussDepth / 2] });
  }
  const columnMesh = instanced(box(0.22, 5.2, 0.22), material(PALETTE.steel, { kind: 'paint' }), columns);
  columnMesh.name = 'Steel columns';
  const trussMesh = instanced(box(0.16, 0.36, trussDepth), material(PALETTE.steel, { kind: 'paint' }), trusses, { shadows: false });
  trussMesh.name = 'Roof trusses';
  group.add(columnMesh, trussMesh);
  for (const z of [rect.z0 + 0.1]) {
    const eave = roundedBox(width, 0.3, 0.2, PALETTE.steel, { radius: 0.03, kind: 'paint' });
    eave.name = 'Eave beam';
    eave.position.set(cx, 5.15, z);
    group.add(eave);
  }
  // Roof: only the back strip is clad (cut-away), corrugated ribs in the accent colour.
  const roofDepth = 3.2;
  const roof = roundedBox(width + 0.3, 0.12, roofDepth, PALETTE.accent, { radius: 0.04, kind: 'paint' });
  roof.name = 'Roof strip';
  roof.position.set(cx, 5.5, rect.z0 + roofDepth / 2 - 0.2);
  group.add(roof);
  const ribs = [];
  for (let x = rect.x0; x <= rect.x1; x += 0.45) ribs.push({ position: [x, 5.58, rect.z0 + roofDepth / 2 - 0.2] });
  const ribMesh = instanced(box(0.08, 0.06, roofDepth), material(PALETTE.accentDark, { kind: 'paint' }), ribs, { shadows: false });
  ribMesh.name = 'Roof ribs';
  group.add(ribMesh);
  const logo = decal(labelTexture('FLEET FLOOR', { width: 512, height: 96, fg: '#ffffff', bg: null, size: 0.6 }), 5, 0.9);
  logo.name = 'Roof logo';
  logo.position.set(rect.x1 - 4, 5.62, rect.z0 + 1.2);
  group.add(logo);
  // Fire extinguisher cabinets on the back wall.
  const cabinets = instanced(box(0.35, 0.6, 0.18), material(PALETTE.red, { kind: 'paint' }),
    [rect.x0 + 3.5, cx, rect.x1 - 3.5].map((x) => ({ position: [x, 1.1, rect.z0 + 0.02] })));
  cabinets.name = 'Extinguisher cabinets';
  group.add(cabinets);

  return { group, slab, rect };
}
