// Seeded random numbers for deterministic simulations (mulberry32). Pure: the generator state is a plain
// uint32 you keep in your own state object, so a cloned state replays exactly the same numbers.

/** One draw: returns [value in [0, 1), next seed]. Pure. */
export function randomStep(seed) {
  const next = (seed + 0x6d2b79f5) >>> 0;
  let r = Math.imul(next ^ (next >>> 15), 1 | next);
  r ^= r + Math.imul(r ^ (r >>> 7), 61 | r);
  return [((r ^ (r >>> 14)) >>> 0) / 4294967296, next];
}

/** Draw from `holder[field]` (default `holder.rng`) and advance it. Returns a number in [0, 1). */
export function drawRandom(holder, field = 'rng') {
  const [value, next] = randomStep(holder[field] >>> 0);
  holder[field] = next;
  return value;
}

/** uint32 seed from text or a number (FNV-1a for text), so `?seed=demo` works. Pure. */
export function seedFrom(value) {
  if (typeof value === 'number' && Number.isFinite(value)) return value >>> 0;
  let hash = 0x811c9dc5;
  for (const char of String(value)) {
    hash ^= char.codePointAt(0);
    hash = Math.imul(hash, 0x01000193);
  }
  return hash >>> 0;
}

/** Convenience generator: { next(), int(n), range(a, b), pick(list), seed }. */
export function createRandom(seed) {
  const holder = { rng: seedFrom(seed) };
  return {
    next: () => drawRandom(holder),
    int: (n) => Math.floor(drawRandom(holder) * n),
    range: (a, b) => a + (b - a) * drawRandom(holder),
    pick: (list) => list[Math.floor(drawRandom(holder) * list.length)],
    get seed() { return holder.rng; },
  };
}
