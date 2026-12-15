import * as THREE from 'three';
import { glow, mesh, sphere, toon } from '../toon.js';

/** Net colours on the board. Keep them equal to the wire colours in the build docs where the docs set any. */
export const NET_COLORS = {
  '+12V': 0xc62828,
  GND: 0x2b2f36,
  PWM: 0xf08a24,
  LED: 0x3a77c9,
};

/** Polyline with rounded corners, so a tube follows straight runs and turns smoothly. */
export function roundedPath(inputPoints, radius = 1.2) {
  // A repeated point gives a zero-length tangent, and TubeGeometry then collapses the whole tube to a line.
  const points = inputPoints.filter((point, index) => index === 0 || point.distanceTo(inputPoints[index - 1]) > 1e-6);
  const result = [points[0].clone()];
  for (let index = 1; index < points.length - 1; index += 1) {
    const previous = points[index - 1];
    const corner = points[index];
    const next = points[index + 1];
    const inLength = corner.distanceTo(previous);
    const outLength = corner.distanceTo(next);
    const cut = Math.min(radius, inLength / 2, outLength / 2);
    result.push(corner.clone().lerp(previous, cut / inLength || 0));
    result.push(corner.clone());
    result.push(corner.clone().lerp(next, cut / outLength || 0));
  }
  result.push(points[points.length - 1].clone());
  const distinct = result.filter((point, index) => index === 0 || point.distanceTo(result[index - 1]) > 1e-6);
  return new THREE.CatmullRomCurve3(distinct, false, 'centripetal');
}

/** Tube along a path of points. Returns the mesh; its curve is on `userData.curve`. */
export function wire(points, color, radius = 0.35, cornerRadius = 1.2) {
  const curve = roundedPath(points, cornerRadius);
  const segments = Math.max(8, Math.round(curve.getLength() / 1.5));
  const tube = mesh(new THREE.TubeGeometry(curve, segments, radius, 8, false), color, { edges: false });
  tube.userData.curve = curve;
  return tube;
}

/** Bright dots that run along a curve. `update(seconds, speed)` moves them; negative speed runs backward, 0 hides them. */
export function signalDots(curve, color, count = 4, radius = 0.7) {
  const group = new THREE.Group();
  const dots = [];
  for (let index = 0; index < count; index += 1) {
    const dot = sphere(radius, glow(color));
    dot.castShadow = false;
    dot.raycast = () => {};
    dot.userData.phase = index / count;
    dots.push(dot);
    group.add(dot);
  }
  const length = curve.getLength();
  let travel = 0;
  return {
    group,
    update(seconds, speed) {
      group.visible = speed !== 0;
      travel = (travel + (speed * seconds * 40) / length + 1) % 1;
      for (const dot of dots) curve.getPointAt((dot.userData.phase + travel) % 1, dot.position);
    },
  };
}

/** Points of a gentle cable arc from `from` to `to`, lifted by `lift` in the middle. */
export function arc(from, to, lift, steps = 8) {
  const points = [];
  for (let step = 0; step <= steps; step += 1) {
    const t = step / steps;
    const point = from.clone().lerp(to, t);
    point.y += Math.sin(Math.PI * t) * lift;
    points.push(point);
  }
  return points;
}

/** Translucent sleeve (heat shrink) between two points. */
export function sleeve(from, to, radius) {
  const length = from.distanceTo(to);
  const tube = mesh(new THREE.CylinderGeometry(radius, radius, length, 16), toon(0x1f2024, { opacity: 0.55 }), { edges: false });
  tube.position.copy(from).add(to).multiplyScalar(0.5);
  tube.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), to.clone().sub(from).normalize());
  return tube;
}
