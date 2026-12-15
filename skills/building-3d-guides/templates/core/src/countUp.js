// Numbers that count smoothly to a new value (KPI cards, telemetry). `tweenValue` is pure; `countUp` drives a
// DOM element with requestAnimationFrame and keeps its own state per element.

/** Value between `from` and `to` at progress t (0..1) with ease-out cubic. Pure. */
export function tweenValue(from, to, t) {
  const clamped = Math.min(1, Math.max(0, t));
  return from + (to - from) * (1 - (1 - clamped) ** 3);
}

const running = new WeakMap(); // element -> { shown, target, start, from, frame }

/**
 * Show `value` in `element`, counting from what it shows now. `format(number) -> text` (default: rounded).
 * `seconds` is the duration; a null/undefined value shows `empty`. Repeated calls with the same value do nothing.
 */
export function countUp(element, value, { format = (n) => String(Math.round(n)), seconds = 0.6, empty = '–' } = {}) {
  if (value === null || value === undefined || Number.isNaN(value)) {
    const entry = running.get(element);
    if (entry?.frame) cancelAnimationFrame(entry.frame);
    running.delete(element);
    element.textContent = empty;
    return;
  }
  const entry = running.get(element);
  if (entry && entry.target === value) return;
  const from = entry ? entry.shown : value;
  const state = { shown: from, target: value, from, start: performance.now(), frame: 0 };
  if (entry?.frame) cancelAnimationFrame(entry.frame);
  running.set(element, state);
  const tick = (now) => {
    const t = seconds > 0 ? (now - state.start) / (seconds * 1000) : 1;
    state.shown = tweenValue(state.from, state.target, t);
    element.textContent = format(state.shown);
    state.frame = t < 1 ? requestAnimationFrame(tick) : 0;
  };
  if (from === value) element.textContent = format(value);
  else state.frame = requestAnimationFrame(tick);
}
