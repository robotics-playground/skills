// Kinematics of a 4-DOF arm: base yaw + planar shoulder / elbow / wrist pitch chain.
// Pure functions, degrees in and out, mm, no three.js and no DOM: the same code can run on the controller.
//
// Robot frame: x forward, y left, z up; origin on the bench under the base axis.
// q = [yaw, shoulder, elbow, wrist] in degrees (see JOINTS in data/product.js for the zero positions).
// Tool pitch = shoulder + elbow + wrist: 0 = tool horizontal, -90 = tool points straight down.

import { GEOMETRY, JOINTS, LENGTHS, PARTS, SERVOS } from '../data/product.js';

const RAD = Math.PI / 180;
const DEG = 180 / Math.PI;
const G = 9.81;
const KGCM_TO_NM = 0.0980665;

export const deg = (radians) => radians * DEG;
export const rad = (degrees) => degrees * RAD;

/** Longest reach from the shoulder axis to the TCP (mm). */
export function maxReach(lengths = LENGTHS) {
  return lengths.l1 + lengths.l2 + lengths.l3;
}

/**
 * Forward kinematics. Returns the TCP { x, y, z, pitch, r } and the joint points in the robot frame
 * (`points.shoulder`, `.elbow`, `.wrist`, `.tcp`, each [x, y, z]) plus the planar values (r, z) per point.
 */
export function forward(q, lengths = LENGTHS) {
  const [yaw, a1, a2, a3] = q.map(rad);
  const { h0, l1, l2, l3 } = lengths;
  const p1 = a1;
  const p2 = a1 + a2;
  const p3 = a1 + a2 + a3;
  const planar = {
    shoulder: [0, h0],
    elbow: [l1 * Math.cos(p1), h0 + l1 * Math.sin(p1)],
    wrist: [l1 * Math.cos(p1) + l2 * Math.cos(p2), h0 + l1 * Math.sin(p1) + l2 * Math.sin(p2)],
  };
  planar.tcp = [planar.wrist[0] + l3 * Math.cos(p3), planar.wrist[1] + l3 * Math.sin(p3)];
  const c = Math.cos(yaw);
  const s = Math.sin(yaw);
  const toXyz = ([r, z]) => [r * c, r * s, z];
  const points = Object.fromEntries(Object.entries(planar).map(([name, point]) => [name, toXyz(point)]));
  const [x, y, z] = points.tcp;
  return { x, y, z, r: planar.tcp[0], pitch: deg(p3), points, planar };
}

/** True when every joint angle is inside its limits (with `tolerance` degrees). */
export function withinLimits(q, joints = JOINTS, tolerance = 1e-6) {
  return q.every((angle, index) => angle >= joints[index].min - tolerance && angle <= joints[index].max + tolerance);
}

/** Degrees to the nearest limit per joint (negative when outside). */
export function limitMargins(q, joints = JOINTS) {
  return q.map((angle, index) => Math.min(angle - joints[index].min, joints[index].max - angle));
}

/** Clamp each joint into its limits. */
export function clampToLimits(q, joints = JOINTS) {
  return q.map((angle, index) => Math.min(joints[index].max, Math.max(joints[index].min, angle)));
}

/**
 * Cheap envelope check before IK: bench, base keep-out cylinder, sphere of reach around the shoulder.
 * Returns { ok, reason, distance } (distance = shoulder axis to target, mm).
 */
export function reachCheck({ x, y, z }, lengths = LENGTHS, keepOut = GEOMETRY.baseKeepOut) {
  const r = Math.hypot(x, y);
  const distance = Math.hypot(r, z - lengths.h0);
  if (z < 0) return { ok: false, reason: 'BELOW BENCH', distance };
  if (r < keepOut.radius && z < keepOut.height) return { ok: false, reason: 'INSIDE BASE KEEP-OUT', distance };
  if (distance > maxReach(lengths) + 1e-9) return { ok: false, reason: `OUT OF REACH · ${Math.round(distance)} > ${maxReach(lengths)} MM`, distance };
  return { ok: true, reason: '', distance };
}

/**
 * Inverse kinematics for one tool pitch (degrees), elbow up. Returns { ok, q, reason }.
 * Joint limits are checked; the wrist takes up the rest of the pitch.
 */
export function inverseAtPitch({ x, y, z }, pitch, { lengths = LENGTHS, joints = JOINTS } = {}) {
  const { h0, l1, l2, l3 } = lengths;
  const yaw = Math.atan2(y, x);
  const r = Math.hypot(x, y);
  const p = rad(pitch);
  const rw = r - l3 * Math.cos(p);
  const zw = z - h0 - l3 * Math.sin(p);
  const cosElbow = (rw * rw + zw * zw - l1 * l1 - l2 * l2) / (2 * l1 * l2);
  if (cosElbow > 1 + 1e-9 || cosElbow < -1 - 1e-9) return { ok: false, q: null, reason: 'OUT OF REACH' };
  const a2 = -Math.acos(Math.min(1, Math.max(-1, cosElbow))); // elbow up: forearm bends down
  const a1 = Math.atan2(zw, rw) - Math.atan2(l2 * Math.sin(a2), l1 + l2 * Math.cos(a2));
  const a3 = p - a1 - a2;
  const q = [deg(yaw), deg(a1), deg(a2), deg(a3)];
  if (!withinLimits(q, joints)) return { ok: false, q, reason: 'JOINT LIMIT' };
  return { ok: true, q, reason: '' };
}

/** Pitch candidates: the preferred one first, then outward in 5° steps. */
export function pitchCandidates(preferred = -90, from = -120, to = 30, step = 5) {
  const list = [];
  for (let pitch = from; pitch <= to + 1e-9; pitch += step) list.push(pitch);
  return [preferred, ...list.filter((pitch) => pitch !== preferred).sort((a, b) => Math.abs(a - preferred) - Math.abs(b - preferred))];
}

/**
 * Inverse kinematics with an automatic tool pitch: tries `pitch` (default: straight down), then the nearest
 * pitches that reach. Returns { ok, q, pitch, reason }. `reason` explains a rejection for the UI.
 */
export function inverse(target, { pitch, preferred = -90, lengths = LENGTHS, joints = JOINTS } = {}) {
  const envelope = reachCheck(target, lengths);
  if (!envelope.ok) return { ok: false, q: null, pitch: null, reason: envelope.reason };
  const candidates = pitch === undefined ? pitchCandidates(preferred) : [pitch];
  let lastReason = 'OUT OF REACH';
  for (const candidate of candidates) {
    const solution = inverseAtPitch(target, candidate, { lengths, joints });
    if (solution.ok) return { ok: true, q: solution.q, pitch: candidate, reason: '' };
    lastReason = solution.reason;
  }
  return { ok: false, q: null, pitch: null, reason: lastReason === 'JOINT LIMIT' ? 'JOINT LIMIT · NO POSE' : 'OUT OF REACH' };
}

/** Point masses (g) along the chain: [link index 1..3, distance from that link's joint (mm), grams]. */
export function massPoints(lengths = LENGTHS, parts = PARTS) {
  const g = (key) => parts[key].mass.value;
  return [
    [1, lengths.l1 / 2, g('upperArm')],
    [1, lengths.l1, g('elbowServo')],
    [2, lengths.l2 / 2, g('forearm')],
    [2, lengths.l2, g('wristServo')],
    [3, 20, g('wristBracket')],
    [3, 30, g('camera')],
    [3, 38, g('gripperServo')],
    [3, 70, g('gears') + g('fingers') + g('pads')],
  ];
}

/**
 * Static gravity torque (N·m) on shoulder, elbow and wrist for pose q and a payload (g) at the TCP.
 * Returns [yaw, shoulder, elbow, wrist]; yaw carries no gravity load.
 */
export function gravityTorques(q, payload = 0, lengths = LENGTHS, parts = PARTS) {
  const { planar } = forward(q, lengths);
  const angles = [rad(q[1]), rad(q[1] + q[2]), rad(q[1] + q[2] + q[3])];
  const starts = [planar.shoulder[0], planar.elbow[0], planar.wrist[0]];
  const points = massPoints(lengths, parts).map(([link, along, grams]) => ({ link, grams, r: starts[link - 1] + along * Math.cos(angles[link - 1]) }));
  points.push({ link: 3, grams: payload, r: planar.tcp[0] });
  const jointR = [planar.shoulder[0], planar.elbow[0], planar.wrist[0]];
  const torque = jointR.map((r0, joint) => points
    .filter((point) => point.link >= joint + 1)
    .reduce((sum, point) => sum + (point.grams / 1000) * G * ((point.r - r0) / 1000), 0));
  return [0, ...torque];
}

/** Gravity load as a percentage of each joint's servo stall torque. */
export function torqueLoad(q, payload = 0, joints = JOINTS, servos = SERVOS) {
  return gravityTorques(q, payload).map((torque, index) => {
    const stall = servos[joints[index].servo].stallTorque.value * KGCM_TO_NM;
    return (Math.abs(torque) / stall) * 100;
  });
}

/**
 * Largest horizontal reach (mm from the base axis, along +x) at height z where IK still finds a pose.
 * Scans outward for the first reachable radius, then bisects the outer edge. Returns 0 when nothing reaches.
 */
export function reachAtHeight(z, { lengths = LENGTHS, joints = JOINTS, tolerance = 0.1 } = {}) {
  const reaches = (r) => inverse({ x: r, y: 0, z }, { lengths, joints }).ok;
  let inside = 0;
  for (let r = 0; r <= maxReach(lengths); r += 5) if (reaches(r)) inside = r;
  if (!inside) return 0;
  let outside = maxReach(lengths) + 1;
  while (outside - inside > tolerance) {
    const middle = (inside + outside) / 2;
    if (reaches(middle)) inside = middle; else outside = middle;
  }
  return inside;
}
