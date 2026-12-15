import * as THREE from 'three';
import { LENGTHS } from '../data/product.js';

// Robot frame (x forward, y left, z up) <-> three.js frame (y up). Same mm units.
//   three.x = robot.x, three.y = robot.z, three.z = -robot.y
// Joint pivots: yaw turns about three +y; pitch joints turn about three +z, which is the pitch axis in the
// arm plane after yaw. A link points along its pivot's +x, so the pivot chain mirrors kinematics.forward().

export const toThree = (x, y, z) => new THREE.Vector3(x, z, -y);
export const fromThree = (vector) => ({ x: vector.x, y: -vector.z, z: vector.y });

/** Empty pivot groups for the chain: yaw > shoulder > elbow > wrist > tcp. */
export function createPivots(lengths = LENGTHS) {
  const yaw = new THREE.Group();
  const shoulder = new THREE.Group();
  const elbow = new THREE.Group();
  const wrist = new THREE.Group();
  const tcp = new THREE.Group();
  yaw.name = 'pivot:yaw';
  shoulder.name = 'pivot:shoulder';
  elbow.name = 'pivot:elbow';
  wrist.name = 'pivot:wrist';
  tcp.name = 'tcp';
  shoulder.position.set(0, lengths.h0, 0);
  elbow.position.set(lengths.l1, 0, 0);
  wrist.position.set(lengths.l2, 0, 0);
  tcp.position.set(lengths.l3, 0, 0);
  yaw.add(shoulder);
  shoulder.add(elbow);
  elbow.add(wrist);
  wrist.add(tcp);
  return { yaw, shoulder, elbow, wrist, tcp };
}

/** Pose the pivots with joint angles q (degrees). */
export function applyPose(pivots, q) {
  const r = THREE.MathUtils.degToRad;
  pivots.yaw.rotation.y = r(q[0]);
  pivots.shoulder.rotation.z = r(q[1]);
  pivots.elbow.rotation.z = r(q[2]);
  pivots.wrist.rotation.z = r(q[3]);
}
