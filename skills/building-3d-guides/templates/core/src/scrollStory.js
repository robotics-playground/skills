// Scroll-driven story: the page scrolls natively (wheel, touch, scrollbar, keyboard), and this module turns the
// scroll position into a story progress 0..1 with `count` stops evenly spaced. A smoothed progress follows the
// raw one so the 3D does not judder; with reduced motion it follows instantly. Pure helpers are exported.

/** Raw progress 0..1 from a scroll position. Pure. */
export function scrollProgress(scrollTop, scrollHeight, viewHeight) {
  const range = scrollHeight - viewHeight;
  if (!(range > 0)) return 0;
  return Math.min(1, Math.max(0, scrollTop / range));
}

/** Scroll position that shows stop `index` of `count`. Pure. */
export function stopScrollTop(index, count, scrollHeight, viewHeight) {
  const range = Math.max(0, scrollHeight - viewHeight);
  if (count < 2) return 0;
  return (Math.min(Math.max(index, 0), count - 1) / (count - 1)) * range;
}

/**
 * Move `current` toward `target` with exponential smoothing: after `halfLife` seconds half the distance is left.
 * Snaps when closer than `epsilon`. halfLife 0 = jump. Pure.
 */
export function approach(current, target, seconds, halfLife = 0.12, epsilon = 1e-4) {
  if (!(halfLife > 0)) return target;
  const next = target + (current - target) * 2 ** (-seconds / halfLife);
  return Math.abs(next - target) < epsilon ? target : next;
}

/** Next stop index from `index` in `direction` (-1 / 1), clamped to 0..count-1. Pure. */
export function stepIndex(index, direction, count) {
  return Math.min(Math.max(index + Math.sign(direction), 0), Math.max(count - 1, 0));
}

/** True when the reader asked the system for reduced motion. */
export function prefersReducedMotion(win = globalThis.window) {
  try {
    return Boolean(win?.matchMedia?.('(prefers-reduced-motion: reduce)').matches);
  } catch {
    return false;
  }
}

/**
 * Scroll story over the document (or a scroll container).
 * options: { count, scroller = document.scrollingElement, halfLife = 0.12, reducedMotion = prefersReducedMotion() }.
 * Call `update(seconds)` every frame; read `progress` (smoothed), `raw`, `index` (nearest stop).
 * `onStop(cb(index))` fires when the nearest stop changes. `goTo(index, { instant })` scrolls there.
 */
export class ScrollStory {
  constructor({ count, scroller = globalThis.document?.scrollingElement, halfLife = 0.12, reducedMotion = prefersReducedMotion() } = {}) {
    if (!(count >= 1)) throw new Error('ScrollStory: count must be >= 1');
    this.count = count;
    this.scroller = scroller;
    this.halfLife = halfLife;
    this.reducedMotion = reducedMotion;
    this.raw = this.read();
    this.progress = this.raw;
    this.index = this.nearest(this.raw);
    this.goal = null; // stop a goTo() is scrolling to, so repeated next() presses keep counting
    this.listeners = new Set();
  }

  read() {
    const s = this.scroller;
    if (!s) return 0;
    const viewHeight = s === globalThis.document?.scrollingElement ? globalThis.innerHeight : s.clientHeight;
    return scrollProgress(s.scrollTop, s.scrollHeight, viewHeight);
  }

  nearest(progress) {
    return this.count < 2 ? 0 : Math.round(progress * (this.count - 1));
  }

  /** listener(index) when the nearest stop changes. Returns an unsubscribe function. */
  onStop(listener) {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  /** Read the scroll position and advance the smoothed progress. Returns the smoothed progress. */
  update(seconds) {
    this.raw = this.read();
    this.progress = this.reducedMotion ? this.raw : approach(this.progress, this.raw, seconds, this.halfLife);
    const index = this.nearest(this.raw);
    if (this.goal !== null && Math.abs(this.raw - this.goal / Math.max(this.count - 1, 1)) < 1e-3) this.goal = null;
    if (index !== this.index) {
      this.index = index;
      for (const listener of this.listeners) listener(index);
    }
    return this.progress;
  }

  /** Scroll to stop `index`. `instant` (default with reduced motion) jumps and also snaps the smoothed value. */
  goTo(index, { instant = this.reducedMotion } = {}) {
    const s = this.scroller;
    if (!s) return;
    const viewHeight = s === globalThis.document?.scrollingElement ? globalThis.innerHeight : s.clientHeight;
    const top = stopScrollTop(index, this.count, s.scrollHeight, viewHeight);
    this.goal = instant ? null : Math.min(Math.max(index, 0), this.count - 1);
    s.scrollTo({ top, behavior: instant ? 'instant' : 'smooth' });
    if (instant) {
      this.raw = this.read();
      this.progress = this.raw;
    }
  }

  /** Stop the story is at or heading to. */
  get current() { return this.goal ?? this.index; }

  next() { this.goTo(stepIndex(this.current, 1, this.count)); }
  back() { this.goTo(stepIndex(this.current, -1, this.count)); }
}
