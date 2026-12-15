// Small timing helpers for DOM/SVG transitions without three.js: easing, reduced-motion check and a
// requestAnimationFrame tween that can be cancelled. Easing functions are pure.

/** Clamp to 0..1. Pure. */
export function unit(t) {
  return Math.min(1, Math.max(0, t));
}

/** Ease in-out cubic on 0..1. Pure. */
export function easeInOutCubic(t) {
  const x = unit(t);
  return x < 0.5 ? 4 * x * x * x : 1 - (-2 * x + 2) ** 3 / 2;
}

/** Linear interpolation. Pure. */
export function lerp(a, b, t) {
  return a + (b - a) * t;
}

/** True when the user asks for reduced motion (or matchMedia is missing: then false). */
export function prefersReducedMotion() {
  try {
    return Boolean(globalThis.matchMedia?.('(prefers-reduced-motion: reduce)').matches);
  } catch {
    return false;
  }
}

/**
 * Run onFrame(easedT, rawT) every animation frame for `seconds`, ending with onFrame(1, 1).
 * Zero seconds, reduced motion or no requestAnimationFrame: one call with 1. Returns cancel().
 */
export function tween(seconds, onFrame, { ease = easeInOutCubic, reduced = prefersReducedMotion() } = {}) {
  const raf = globalThis.requestAnimationFrame;
  if (!(seconds > 0) || reduced || !raf) {
    onFrame(1, 1);
    return () => {};
  }
  let frame = 0;
  let cancelled = false;
  const start = globalThis.performance?.now?.() ?? Date.now();
  const tick = (now) => {
    if (cancelled) return;
    const raw = unit((now - start) / (seconds * 1000));
    onFrame(ease(raw), raw);
    if (raw < 1) frame = raf(tick);
  };
  frame = raf(tick);
  return () => {
    cancelled = true;
    globalThis.cancelAnimationFrame?.(frame);
  };
}
