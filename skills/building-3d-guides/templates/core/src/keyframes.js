// Keyframe tracks for scroll stories and other timelines. One key per stop; a progress value 0..1 runs from the
// first stop to the last. Between two stops the value eases with a hold near each stop, so the picture rests while
// the reader is "at" a stop and moves only between stops. Everything here is pure (no three.js, no DOM).

/** Clamp to 0..1. */
const clamp01 = (value) => Math.min(1, Math.max(0, value));

/** Smootherstep (C2): 0 at 0, 1 at 1, zero first and second derivative at both ends. */
export function smootherstep(t) {
  const x = clamp01(t);
  return x * x * x * (x * (x * 6 - 15) + 10);
}

/**
 * Ease with a hold at both ends: the first and last `hold` share of t stay at 0 and 1, the middle eases with
 * smootherstep. Monotonic and continuous. hold 0 = plain smootherstep; hold must be < 0.5.
 */
export function holdEase(t, hold = 0.15) {
  const h = Math.min(Math.max(hold, 0), 0.49);
  return smootherstep((t - h) / (1 - 2 * h));
}

/** Linear mix of two numbers. */
export const lerp = (a, b, t) => a + (b - a) * t;

/**
 * Where a progress value (0..1) falls between `count` evenly spaced stops.
 * Returns { from, to, t } with from/to stop indices and t the raw 0..1 position between them.
 * At or past the last stop: from = to = count - 1, t = 0.
 */
export function segmentAt(progress, count) {
  if (count < 2) return { from: 0, to: 0, t: 0 };
  const scaled = clamp01(progress) * (count - 1);
  const from = Math.min(Math.floor(scaled), count - 1);
  if (from >= count - 1) return { from: count - 1, to: count - 1, t: 0 };
  return { from, to: from + 1, t: scaled - from };
}

/** Progress value (0..1) of stop `index` out of `count`. */
export function stopProgress(index, count) {
  return count < 2 ? 0 : Math.min(Math.max(index, 0), count - 1) / (count - 1);
}

/** Index of the stop nearest to `progress`. */
export function nearestStop(progress, count) {
  return count < 2 ? 0 : Math.round(clamp01(progress) * (count - 1));
}

/**
 * Mix two key values: numbers, arrays of numbers (same length) or plain objects of those (same keys).
 * Booleans, strings and other values switch at t >= 0.5.
 */
export function mixValue(a, b, t) {
  if (typeof a === 'number' && typeof b === 'number') return lerp(a, b, t);
  if (Array.isArray(a) && Array.isArray(b) && a.length === b.length) return a.map((value, index) => mixValue(value, b[index], t));
  if (a && b && typeof a === 'object' && typeof b === 'object' && !Array.isArray(a) && !Array.isArray(b)) {
    const result = {};
    for (const key of new Set([...Object.keys(a), ...Object.keys(b)])) {
      result[key] = key in a && key in b ? mixValue(a[key], b[key], t) : (key in a ? a[key] : b[key]);
    }
    return result;
  }
  return t >= 0.5 ? b : a;
}

/**
 * Value of a track (one key per stop) at `progress`. options: { hold = 0.15, ease = holdEase }.
 * Returns { value, from, to, t, eased }.
 */
export function sampleTrack(keys, progress, { hold = 0.15, ease = holdEase } = {}) {
  if (!keys.length) throw new Error('sampleTrack: empty track');
  const { from, to, t } = segmentAt(progress, keys.length);
  const eased = from === to ? 0 : ease(t, hold);
  return { value: mixValue(keys[from], keys[to], eased), from, to, t, eased };
}
