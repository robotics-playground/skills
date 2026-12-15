// Helpers to write lesson scenes as "base + changes". Every step still stores a full scene state.

const LISTS = ['nodes', 'edges', 'tokens', 'queues', 'chips'];

/**
 * New scene from `base`: `remove` drops ids, `patch` merges props into items by id, lists append items,
 * `highlight` replaces the highlight list.
 */
export function compose(base, changes = {}) {
  const { remove = [], patch = {}, highlight = [] } = changes;
  const scene = { highlight: [...highlight] };
  for (const list of LISTS) {
    const kept = (base[list] ?? [])
      .filter((item) => !remove.includes(item.id))
      .map((item) => (patch[item.id] ? { ...item, ...patch[item.id] } : item));
    scene[list] = [...kept, ...(changes[list] ?? [])];
  }
  return scene;
}

/** Python source → lines (trailing newline removed). */
export function codeLines(text) {
  return text.replace(/^\n/, '').replace(/\s+$/, '').split('\n');
}

/** 1-based line number of the first line containing `needle` in `text` (throws when missing). */
export function lineOf(text, needle, from = 1) {
  const lines = codeLines(text);
  for (let i = from - 1; i < lines.length; i += 1) if (lines[i].includes(needle)) return i + 1;
  throw new Error(`code line not found: ${needle}`);
}

/** Range [first, last] from the line containing `start` to the line containing `end` (inclusive). */
export function span(text, start, end = start) {
  const first = lineOf(text, start);
  return [first, lineOf(text, end, first)];
}
