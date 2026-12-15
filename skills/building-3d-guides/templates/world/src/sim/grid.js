// Lane graph and path finding on the character map (see src/data/model.js). Pure functions, no three.js.

const STEPS = { '>': [1, 0], '<': [-1, 0], v: [0, 1], '^': [0, -1] };
const LANE = new Set(['>', '<', 'v', '^', '+']);
const SPUR = new Set(['C', 'H', 'T']);

/** Cell key of [col, row] on a map `width` cells wide. */
export const keyOf = (col, row, width) => row * width + col;

/**
 * @typedef {object} Graph
 * @property {number} width
 * @property {number} height
 * @property {string[]} map
 * @property {Map<number, number[]>} out   cell key -> keys it may drive to (spurs included)
 * @property {Set<number>} spurs           dead-end cells entered only as a goal (chargers, parking)
 * @property {Set<number>} road            tugger road cells
 * @property {Set<number>} lanes           AMR lane cells
 */

/** Character at [col, row], or ' ' outside the map. */
export function charAt(map, col, row) {
  return map[row]?.[col] ?? ' ';
}

// Direction(s) a lane cell allows. A crossing takes the arrows of the lanes that meet there.
function laneSteps(map, col, row) {
  const char = charAt(map, col, row);
  if (STEPS[char]) return [STEPS[char]];
  const steps = [];
  const scan = (dc, dr) => {
    for (let c = col + dc, r = row + dr; ; c += dc, r += dr) {
      const found = charAt(map, c, r);
      if (found === '+') continue;
      return found;
    }
  };
  for (const char2 of [scan(-1, 0), scan(1, 0)]) if (char2 === '<' || char2 === '>') steps.push(STEPS[char2]);
  for (const char2 of [scan(0, -1), scan(0, 1)]) if (char2 === '^' || char2 === 'v') steps.push(STEPS[char2]);
  // Unique directions only (both neighbours of a crossing usually carry the same arrow).
  return steps.filter((step, index) => steps.findIndex((other) => other[0] === step[0] && other[1] === step[1]) === index);
}

/**
 * Build the drive graph. `spurLinks` is a list of [spurCell, accessCell] pairs ([col, row] each), from the zones:
 * a spur is reached from its access cell and left back onto it.
 * @returns {Graph}
 */
export function buildGraph(map, spurLinks = []) {
  const width = Math.max(...map.map((row) => row.length));
  const height = map.length;
  const out = new Map();
  const spurs = new Set();
  const road = new Set();
  const lanes = new Set();
  const key = (col, row) => keyOf(col, row, width);
  const add = (from, to) => {
    if (!out.has(from)) out.set(from, []);
    if (!out.get(from).includes(to)) out.get(from).push(to);
  };

  for (let row = 0; row < height; row += 1) {
    for (let col = 0; col < width; col += 1) {
      const char = charAt(map, col, row);
      if (LANE.has(char)) {
        lanes.add(key(col, row));
        for (const [dc, dr] of laneSteps(map, col, row)) {
          if (LANE.has(charAt(map, col + dc, row + dr))) add(key(col, row), key(col + dc, row + dr));
        }
        if (!out.has(key(col, row))) out.set(key(col, row), []);
      } else if (char === '=') {
        road.add(key(col, row));
        for (const [dc, dr] of Object.values(STEPS)) {
          if (charAt(map, col + dc, row + dr) === '=') add(key(col, row), key(col + dc, row + dr));
        }
      }
    }
  }
  for (const [[sc, sr], [ac, ar]] of spurLinks) {
    if (!SPUR.has(charAt(map, sc, sr))) throw new Error(`Spur [${sc}, ${sr}] is "${charAt(map, sc, sr)}", not C/H/T`);
    const spur = key(sc, sr);
    const access = key(ac, ar);
    spurs.add(spur);
    add(access, spur);
    add(spur, access);
  }
  return { width, height, map, out, spurs, road, lanes };
}

/** [col, row] of a cell key. */
export function cellOf(key, graph) {
  return [key % graph.width, Math.floor(key / graph.width)];
}

/** Cells reachable from `start` (spurs not passed through). */
export function reachable(graph, start) {
  const seen = new Set([start]);
  const queue = [start];
  while (queue.length) {
    const current = queue.shift();
    if (graph.spurs.has(current) && current !== start) continue;
    for (const next of graph.out.get(current) ?? []) {
      if (!seen.has(next)) {
        seen.add(next);
        queue.push(next);
      }
    }
  }
  return seen;
}

// Small binary heap of [priority, order, key]; `order` keeps ties deterministic.
class Heap {
  constructor() { this.items = []; }
  get size() { return this.items.length; }
  less(a, b) { return a[0] < b[0] || (a[0] === b[0] && a[1] < b[1]); }
  push(item) {
    const items = this.items;
    items.push(item);
    for (let i = items.length - 1; i > 0;) {
      const parent = (i - 1) >> 1;
      if (!this.less(items[i], items[parent])) break;
      [items[i], items[parent]] = [items[parent], items[i]];
      i = parent;
    }
  }
  pop() {
    const items = this.items;
    const top = items[0];
    const last = items.pop();
    if (items.length) {
      items[0] = last;
      for (let i = 0; ;) {
        const left = 2 * i + 1;
        const right = left + 1;
        let best = i;
        if (left < items.length && this.less(items[left], items[best])) best = left;
        if (right < items.length && this.less(items[right], items[best])) best = right;
        if (best === i) break;
        [items[i], items[best]] = [items[best], items[i]];
        i = best;
      }
    }
    return top;
  }
}

/**
 * A* from `start` to `goal` (cell keys). Spur cells are entered only when they are the goal.
 * `avoid` (Set of keys) adds a large cost to cells, used to drive around a robot that blocks the way.
 * Each turn costs a little extra, so robots prefer straight runs. Returns the cells after `start`
 * up to and including `goal`, [] when start === goal, or null when there is no path.
 */
export function findPath(graph, start, goal, { avoid = null, turnCost = 0.4 } = {}) {
  if (start === goal) return [];
  const [gc, gr] = cellOf(goal, graph);
  const heuristic = (key) => {
    const [c, r] = cellOf(key, graph);
    return Math.abs(c - gc) + Math.abs(r - gr);
  };
  // State = cell + the cell we came from (so turns can be priced).
  const cost = new Map();
  const came = new Map();
  const heap = new Heap();
  let order = 0;
  const startState = `${start}:-1`;
  cost.set(startState, 0);
  heap.push([heuristic(start), order++, start, -1]);
  while (heap.size) {
    const [, , current, previous] = heap.pop();
    const state = `${current}:${previous}`;
    if (current === goal) {
      const path = [];
      for (let s = state; s !== startState; s = came.get(s)) path.push(Number(s.split(':')[0]));
      return path.reverse();
    }
    const base = cost.get(state);
    for (const next of graph.out.get(current) ?? []) {
      if (graph.spurs.has(next) && next !== goal) continue;
      if (graph.spurs.has(current) && current !== start) continue;
      let step = 1;
      if (avoid?.has(next)) step += 40;
      if (previous >= 0 && next - current !== current - previous) step += turnCost;
      const nextState = `${next}:${current}`;
      const total = base + step;
      if (total < (cost.get(nextState) ?? Infinity)) {
        cost.set(nextState, total);
        came.set(nextState, state);
        heap.push([total + heuristic(next), order++, next, current]);
      }
    }
  }
  return null;
}
