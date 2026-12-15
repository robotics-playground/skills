// Arm simulation: joint state, target, trajectory, gripper, blocks and the demo routine in one place.
// No three.js and no DOM. The 3D model and the panels only read `state` and `telemetry()`.

import { GRIPPER, JOINTS, LENGTHS, PRODUCT, WORKCELL } from '../data/product.js';
import { forward, inverse, limitMargins, torqueLoad } from './kinematics.js';
import { PickPlaceDemo } from './demo.js';
import { planJointMove, planWithTcpCap } from './trajectory.js';

const GRASP_TOLERANCE = 8; // mm between TCP and block centre to count as a grasp (decided)

/** Rest height of a block centre dropped at (x, y): on the tray floor inside the tray, else on the mat. */
export function restHeight(x, y, workcell = WORKCELL) {
  const { center, size, floor } = workcell.tray;
  const inside = Math.abs(x - center[0]) < size[0] / 2 && Math.abs(y - center[1]) < size[1] / 2;
  return (inside ? floor : 0) + workcell.block.size / 2;
}

export function initialBlocks(workcell = WORKCELL) {
  return workcell.blocks.map(({ id, color, at: [x, y] }) => ({ id, color, x, y, z: restHeight(x, y, workcell), yaw: 0 }));
}

export class ArmSim {
  constructor({ joints = JOINTS, lengths = LENGTHS, workcell = WORKCELL, gripper = GRIPPER } = {}) {
    this.joints = joints;
    this.lengths = lengths;
    this.workcell = workcell;
    this.gripperSpec = gripper;
    this.maxTcpSpeed = PRODUCT.maxTcpSpeed.value;
    const home = joints.map((joint) => joint.home);
    const tcp = forward(home, lengths);
    this.state = {
      time: 0,
      q: home,
      qd: home.map(() => 0),
      power: true,
      camera: true,
      led: true,
      gripper: 0, // 0 open .. 1 closed (finger travel)
      gripperClosed: false,
      held: null,
      target: { x: tcp.x, y: tcp.y, z: tcp.z },
      pitch: tcp.pitch,
      reachable: true,
      note: 'READY',
      tcp,
      tcpSpeed: 0,
      blocks: initialBlocks(workcell),
      demo: null,
      moving: false,
    };
    this.move = null;
    this.moveTime = 0;
    this.listeners = new Set();
  }

  /** listener(state) after commands that change what the panels show. */
  onChange(listener) {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  changed() { for (const listener of this.listeners) listener(this.state); }

  get busy() {
    const s = this.state;
    const gripperGoal = s.gripperClosed ? this.closedTravel() : 0;
    return Boolean(this.move) || Math.abs(s.gripper - gripperGoal) > 1e-6;
  }

  get held() { return this.state.held; }

  blockById(id) { return this.state.blocks.find((block) => block.id === id); }

  /** Finger travel where closing stops: on the held block, or fully closed. */
  closedTravel() {
    const s = this.state;
    if (!s.held) return 1;
    return 1 - this.workcell.block.size / this.gripperSpec.stroke;
  }

  /** Gap between the finger pads (mm). */
  gripperWidth() { return this.gripperSpec.stroke * (1 - this.state.gripper); }

  /** Plan a joint move to q (degrees). */
  moveJoints(q) {
    if (!this.state.power) return { ok: false, reason: 'POWER OFF' };
    this.move = planWithTcpCap(this.state.q, q, this.joints, (pose) => forward(pose, this.lengths), this.maxTcpSpeed);
    this.moveTime = 0;
    this.state.moving = true;
    return { ok: true, duration: this.move.duration };
  }

  /** Send the TCP to a point (robot frame, mm). Rejects unreachable points with a reason. */
  setTarget(point, { pitch } = {}) {
    const s = this.state;
    if (!s.power) {
      s.note = 'POWER OFF';
      this.changed();
      return { ok: false, reason: 'POWER OFF' };
    }
    const solution = inverse(point, { pitch, lengths: this.lengths, joints: this.joints });
    s.target = { x: point.x, y: point.y, z: point.z };
    s.reachable = solution.ok;
    if (!solution.ok) {
      s.note = solution.reason;
      this.changed();
      return solution;
    }
    s.pitch = solution.pitch;
    s.note = 'MOVING';
    this.moveJoints(solution.q);
    this.changed();
    return solution;
  }

  /** Close (true) or open (false) the gripper. */
  setGripper(closed) {
    if (!this.state.power) return;
    this.state.gripperClosed = closed;
    if (!closed) this.release();
    this.changed();
  }

  home() {
    const q = this.joints.map((joint) => joint.home);
    const tcp = forward(q, this.lengths);
    this.state.target = { x: tcp.x, y: tcp.y, z: tcp.z };
    this.state.reachable = true;
    this.state.note = 'HOMING';
    this.moveJoints(q);
    this.changed();
  }

  setPower(on) {
    const s = this.state;
    s.power = on;
    if (!on) {
      this.move = null;
      s.moving = false;
      s.qd = s.qd.map(() => 0);
      s.demo = null;
      s.note = 'POWER OFF';
    } else {
      s.note = 'READY';
    }
    this.changed();
  }

  startDemo() {
    if (!this.state.power) this.setPower(true);
    this.resetBlocks();
    this.state.demo = new PickPlaceDemo(this.workcell, this.workcell.blocks.map((block) => block.id));
    this.state.note = 'DEMO';
    this.changed();
  }

  stopDemo() {
    this.state.demo = null;
    this.state.note = 'READY';
    this.changed();
  }

  resetBlocks() {
    this.state.held = null;
    this.state.blocks = initialBlocks(this.workcell);
  }

  /** Grasp the block between the fingers, if any. */
  tryGrasp() {
    const { tcp } = this.state;
    const block = this.state.blocks.find((candidate) => Math.hypot(candidate.x - tcp.x, candidate.y - tcp.y, candidate.z - tcp.z) < GRASP_TOLERANCE);
    if (block) this.state.held = block.id;
  }

  release() {
    const s = this.state;
    if (!s.held) return;
    const block = this.blockById(s.held);
    block.z = restHeight(block.x, block.y, this.workcell);
    s.held = null;
  }

  /** Advance the simulation by `seconds` (simulation time). */
  step(seconds) {
    const s = this.state;
    s.time += seconds;
    if (s.demo && s.power) {
      s.demo.step(this);
      if (s.demo.finished) {
        s.note = s.demo.done ? 'DEMO DONE' : s.demo.label();
        this.lastDemo = s.demo;
        s.demo = null;
        this.changed();
      }
    }
    const previous = s.tcp;
    if (this.move && s.power) {
      this.moveTime += seconds;
      const sample = this.move.sample(this.moveTime);
      s.q = sample.q;
      s.qd = sample.qd;
      if (sample.done) {
        s.q = [...this.move.to];
        s.qd = s.qd.map(() => 0);
        this.move = null;
        s.moving = false;
        if (s.note === 'MOVING' || s.note === 'HOMING') s.note = 'AT TARGET';
      }
    }
    // Gripper: constant finger speed; closing stops on a block.
    if (s.power) {
      if (s.gripperClosed && !s.held) this.tryGrasp();
      const goal = s.gripperClosed ? this.closedTravel() : 0;
      const rate = seconds / this.gripperSpec.closeSeconds;
      s.gripper = s.gripper < goal ? Math.min(goal, s.gripper + rate) : Math.max(goal, s.gripper - rate);
    }
    s.tcp = forward(s.q, this.lengths);
    s.tcpSpeed = seconds > 0 ? Math.hypot(s.tcp.x - previous.x, s.tcp.y - previous.y, s.tcp.z - previous.z) / seconds : 0;
    if (s.held) {
      const block = this.blockById(s.held);
      Object.assign(block, { x: s.tcp.x, y: s.tcp.y, z: s.tcp.z, yaw: s.q[0] });
    }
  }

  /** Numbers for the JOINTS // KINEMATICS panel. */
  telemetry() {
    const s = this.state;
    const payload = s.held ? this.workcell.block.mass : 0;
    return {
      q: s.q,
      qd: s.qd,
      margins: limitMargins(s.q, this.joints),
      load: torqueLoad(s.q, payload, this.joints),
      tcp: s.tcp,
      speed: s.tcpSpeed,
      gripperWidth: this.gripperWidth(),
      payload,
    };
  }
}
