// Pick-and-place demo routine: a small state machine that sends one command at a time to the arm and waits
// until the arm is idle before the next. Pure (no three.js, no DOM). The firmware runs the same phases.

/** Phases per block, in order. */
export const PHASES = ['open', 'approach', 'descend', 'grip', 'lift', 'carry', 'lower', 'release', 'retreat'];

export class PickPlaceDemo {
  /** workcell: { places: [[x, y]], hover, homePitch, block: { size } }; blockIds: blocks to move, in order. */
  constructor(workcell, blockIds) {
    this.workcell = workcell;
    this.queue = [...blockIds];
    this.index = 0;
    this.phase = 0;
    this.state = 'running'; // running | home | done | failed
    this.reason = '';
    this.log = [];
  }

  get done() { return this.state === 'done'; }
  get failed() { return this.state === 'failed'; }
  get finished() { return this.state === 'done' || this.state === 'failed'; }

  /** Text for the panel, e.g. "B2 · CARRY · 2/3". */
  label() {
    if (this.state === 'done') return 'DONE';
    if (this.state === 'failed') return `STOPPED · ${this.reason}`;
    if (this.state === 'home') return 'HOME';
    return `${this.queue[this.index]} · ${PHASES[this.phase].toUpperCase()} · ${this.index + 1}/${this.queue.length}`;
  }

  fail(reason) {
    this.state = 'failed';
    this.reason = reason;
    this.log.push(`FAIL ${reason}`);
  }

  /** Call every simulation step. `arm` has busy, blockById(id), setTarget(xyz, { pitch }), setGripper(closed), home(), held. */
  step(arm) {
    if (this.finished || arm.busy) return;
    if (this.state === 'home') {
      this.state = 'done';
      this.log.push('DONE');
      return;
    }
    const id = this.queue[this.index];
    const block = arm.blockById(id);
    const [px, py] = this.workcell.places[this.index];
    const { hover, homePitch } = this.workcell;
    const grasp = { x: block.x, y: block.y, z: block.z };
    const place = { x: px, y: py, z: this.workcell.block.size / 2 };
    const above = (point) => ({ ...point, z: point.z + hover });
    const go = (point) => {
      const result = arm.setTarget(point, { pitch: homePitch });
      if (!result.ok) this.fail(`${id} ${result.reason}`);
    };
    const name = PHASES[this.phase];
    this.log.push(`${id} ${name}`);
    switch (name) {
      case 'open': arm.setGripper(false); break;
      case 'approach': go(above(grasp)); break;
      case 'descend': go(grasp); break;
      case 'grip': arm.setGripper(true); break;
      case 'lift':
        if (arm.held !== id) { this.fail(`${id} NOT GRIPPED`); return; }
        go(above(grasp)); break;
      case 'carry': go(above(place)); break;
      case 'lower': go(place); break;
      case 'release': arm.setGripper(false); break;
      case 'retreat': go(above(place)); break;
      default: break;
    }
    if (this.failed) return;
    this.phase += 1;
    if (this.phase >= PHASES.length) {
      this.phase = 0;
      this.index += 1;
      if (this.index >= this.queue.length) {
        this.state = 'home';
        arm.home();
      }
    }
  }
}
