// Time controller for step animations: play / pause, speed, step back / forward, restart. No three.js, no DOM.

/** Allowed playback speeds. */
export const SPEEDS = [0.5, 1, 2];

/**
 * Phase of step `stepIndex` while playback is at `currentIndex` with `progress` 0..1. Pure.
 * Returns { state: 'done' | 'active' | 'pending', t } where t is 1 for done, progress for active, 0 for pending.
 */
export function stepPhase(stepIndex, currentIndex, progress) {
  if (stepIndex < currentIndex) return { state: 'done', t: 1 };
  if (stepIndex > currentIndex) return { state: 'pending', t: 0 };
  return { state: 'active', t: Math.min(1, Math.max(0, progress)) };
}

/**
 * Playback over a list of step durations (seconds at 1x).
 * Events (`on(name, listener)`): 'change' (any state change), 'step' (index changed: listener(index)),
 * 'complete' (a step finished: listener(index)), 'end' (last step finished).
 */
export class Playback {
  constructor({ durations = [], speed = 1, autoAdvance = true } = {}) {
    this.listeners = { change: new Set(), step: new Set(), complete: new Set(), end: new Set() };
    this.autoAdvance = autoAdvance;
    this.speed = SPEEDS.includes(speed) ? speed : 1;
    this.setSteps(durations);
  }

  /** Replace the steps; resets to step 0, paused. */
  setSteps(durations) {
    this.durations = durations.map((value) => Math.max(0.01, Number(value) || 1));
    this.index = 0;
    this.progress = 0;
    this.playing = false;
    this.emit('change');
  }

  get count() { return this.durations.length; }
  /** True when the last step has finished. */
  get finished() { return this.count === 0 || (this.index === this.count - 1 && this.progress >= 1); }

  on(name, listener) {
    this.listeners[name].add(listener);
    return () => this.listeners[name].delete(listener);
  }

  emit(name, value) {
    for (const listener of this.listeners[name]) listener(value);
  }

  play() {
    if (this.count === 0) return;
    if (this.finished) this.seek(0);
    this.playing = true;
    this.emit('change');
  }

  pause() {
    this.playing = false;
    this.emit('change');
  }

  toggle() {
    if (this.playing) this.pause(); else this.play();
    return this.playing;
  }

  /** Set the speed; snaps to the nearest of SPEEDS. */
  setSpeed(value) {
    this.speed = SPEEDS.reduce((best, option) => (Math.abs(option - value) < Math.abs(best - value) ? option : best), SPEEDS[0]);
    this.emit('change');
    return this.speed;
  }

  /** Next speed in SPEEDS, wrapping round. */
  cycleSpeed() {
    return this.setSpeed(SPEEDS[(SPEEDS.indexOf(this.speed) + 1) % SPEEDS.length]);
  }

  /** Jump to a step (clamped) at `progress` 0..1. Keeps the play state. */
  seek(index, progress = 0) {
    if (this.count === 0) return;
    const next = Math.min(this.count - 1, Math.max(0, Math.round(index)));
    const changed = next !== this.index;
    this.index = next;
    this.progress = Math.min(1, Math.max(0, progress));
    if (changed) this.emit('step', this.index);
    this.emit('change');
  }

  /** Finish the current step and go to the next one. On the last step: finish it. */
  next() {
    if (this.count === 0) return;
    this.emit('complete', this.index);
    if (this.index < this.count - 1) this.seek(this.index + 1, 0);
    else {
      this.progress = 1;
      this.playing = false;
      this.emit('end');
      this.emit('change');
    }
  }

  /** Previous step from its start. On step 0: restart step 0. */
  back() {
    this.seek(this.index - 1, 0);
  }

  /** Step 0, from the start, playing. */
  restart() {
    this.seek(0, 0);
    this.play();
  }

  /** Advance time. Call once per frame with the frame time in seconds. */
  update(seconds) {
    if (!this.playing || this.count === 0) return;
    this.progress += (seconds * this.speed) / this.durations[this.index];
    if (this.progress < 1) {
      this.emit('change');
      return;
    }
    this.emit('complete', this.index);
    if (this.autoAdvance && this.index < this.count - 1) {
      this.index += 1;
      this.progress = 0;
      this.emit('step', this.index);
    } else {
      this.progress = 1;
      this.playing = false;
      if (this.index === this.count - 1) this.emit('end');
    }
    this.emit('change');
  }
}
