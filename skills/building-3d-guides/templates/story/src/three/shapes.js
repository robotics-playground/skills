import * as THREE from 'three';
import { cachedGeometry, mesh } from '@core/geometry.js';

// 2D outlines and the solids made from them: gears with real tooth counts, hollow case walls, arc segments.
// Every solid here is closed (a proper volume), so the core cutaway can cap its cut faces.

/** Rounded rectangle centred on (cx, cy): a Shape, or a Path for use as a hole (ExtrudeGeometry fixes winding). */
export function roundedRect(width, height, radius, { cx = 0, cy = 0, hole = false } = {}) {
  const path = hole ? new THREE.Path() : new THREE.Shape();
  const x0 = cx - width / 2;
  const y0 = cy - height / 2;
  const x1 = cx + width / 2;
  const y1 = cy + height / 2;
  const r = Math.min(radius, width / 2, height / 2);
  path.moveTo(x0 + r, y0);
  path.lineTo(x1 - r, y0);
  path.absarc(x1 - r, y0 + r, r, -Math.PI / 2, 0, false);
  path.lineTo(x1, y1 - r);
  path.absarc(x1 - r, y1 - r, r, 0, Math.PI / 2, false);
  path.lineTo(x0 + r, y1);
  path.absarc(x0 + r, y1 - r, r, Math.PI / 2, Math.PI, false);
  path.lineTo(x0, y0 + r);
  path.absarc(x0 + r, y0 + r, r, Math.PI, Math.PI * 1.5, false);
  return path;
}

/** Circle path (a hole by default). */
export function circlePath(x, y, radius, hole = true) {
  const path = hole ? new THREE.Path() : new THREE.Shape();
  path.absarc(x, y, radius, 0, Math.PI * 2, hole);
  return path;
}

/**
 * Spur gear outline: `teeth` trapezoid teeth at `module` (pitch radius m·z/2, tip +m, root −1.25 m), a centre
 * bore and, on big gears, round lightening holes.
 */
export function gearShape(teeth, module, { bore = 0.75, lightening = 0 } = {}) {
  const pitch = (module * teeth) / 2;
  const tip = pitch + module;
  const root = Math.max(pitch - 1.25 * module, bore + 0.3);
  const shape = new THREE.Shape();
  const step = (Math.PI * 2) / teeth;
  for (let i = 0; i < teeth; i += 1) {
    const a = i * step;
    const points = [
      [root, a - step * 0.27],
      [tip, a - step * 0.14],
      [tip, a + step * 0.14],
      [root, a + step * 0.27],
    ];
    for (const [index, [r, angle]] of points.entries()) {
      const x = r * Math.cos(angle);
      const y = r * Math.sin(angle);
      if (i === 0 && index === 0) shape.moveTo(x, y); else shape.lineTo(x, y);
    }
  }
  shape.closePath();
  shape.holes.push(circlePath(0, 0, bore));
  if (lightening > 0) {
    const ring = (root + bore) / 2;
    const size = Math.min((root - bore) * 0.32, ring * Math.sin(Math.PI / lightening) * 0.7);
    for (let i = 0; i < lightening; i += 1) {
      const angle = (i / lightening) * Math.PI * 2 + Math.PI / lightening;
      shape.holes.push(circlePath(ring * Math.cos(angle), ring * Math.sin(angle), size));
    }
  }
  return shape;
}

/** Annular sector (arc magnet, pole shoe): radii r0..r1, from angle a0 to a1 (radians). */
export function sectorShape(r0, r1, a0, a1) {
  const shape = new THREE.Shape();
  shape.moveTo(r0 * Math.cos(a0), r0 * Math.sin(a0));
  shape.absarc(0, 0, r1, a0, a1, false);
  shape.absarc(0, 0, r0, a1, a0, true);
  shape.closePath();
  return shape;
}

/**
 * Extrude a shape drawn in plan upward along +y by `height`, bottom at y = 0. Shape (u, v) maps to world
 * (x = u, z = -v); the shapes here are symmetric, so the sign of z does not matter. Cached by key.
 */
export function plateY(key, shape, height, color, { bevel = 0, curveSegments = 16, ...options } = {}) {
  const geometry = cachedGeometry(`plateY:${key}`, () => {
    const g = new THREE.ExtrudeGeometry(shape, {
      depth: height, curveSegments, bevelEnabled: bevel > 0, bevelSize: bevel, bevelThickness: bevel, bevelSegments: 2,
    });
    g.rotateX(-Math.PI / 2); // extrusion along +z becomes +y
    if (bevel > 0) g.translate(0, bevel, 0);
    return g;
  });
  return mesh(geometry, color, options);
}
