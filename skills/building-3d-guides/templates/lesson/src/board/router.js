// Wire router for the solder side of the perfboard.
// Coordinates are hole units (column, row); the router works on a half-hole grid, so a wire can run
// along a hole row or between two hole rows. Insulated wires may cross at right angles, but never
// share a run, never turn on another wire, and never touch a pad of another net.

const STEP_COST = 1;
const TURN_COST = 4;
const CROSS_COST = 6;
const DIRECTIONS = [[1, 0], [-1, 0], [0, 1], [0, -1]];
const HORIZONTAL = 1;
const VERTICAL = 2;
const NODE = 3;
const CROSSING = 4;

class MinHeap {
  constructor() { this.items = []; }
  get size() { return this.items.length; }
  push(item) {
    const { items } = this;
    items.push(item);
    let index = items.length - 1;
    while (index > 0) {
      const parent = (index - 1) >> 1;
      if (items[parent].cost <= item.cost) break;
      items[index] = items[parent];
      index = parent;
    }
    items[index] = item;
  }
  pop() {
    const { items } = this;
    const top = items[0];
    const last = items.pop();
    if (items.length > 0) {
      let index = 0;
      for (;;) {
        const left = index * 2 + 1;
        const right = left + 1;
        let smallest = index;
        if (left < items.length && items[left].cost < (smallest === index ? last.cost : items[smallest].cost)) smallest = left;
        if (right < items.length && items[right].cost < (smallest === index ? last.cost : items[smallest].cost)) smallest = right;
        if (smallest === index) break;
        items[index] = items[smallest];
        index = smallest;
      }
      items[index] = last;
    }
    return top;
  }
}

/**
 * board: { columns, rows, pads: [{ column, row, net }], buses: [{ net, points: [[c, r], ...] }],
 *          nets: [{ net, pads: [[c, r], ...] }] in routing order }.
 * Pads with net null are soldered but unconnected; no wire may touch them.
 * Returns { wires: [{ net, points: [[c, r], ...] }], failures: [{ net, pad }] }.
 */
export function routeBoard(board) {
  const width = (board.columns - 1) * 2 + 1;
  const height = (board.rows - 1) * 2 + 1;
  const keyOf = (x, z) => z * width + x;
  const padNet = new Map();
  for (const pad of board.pads) padNet.set(keyOf(pad.column * 2, pad.row * 2), pad.net);
  const owner = new Array(width * height).fill(null);
  const kind = new Uint8Array(width * height);
  const wires = [];
  const failures = [];

  const markPath = (net, path) => {
    path.forEach(([x, z], index) => {
      const key = keyOf(x, z);
      if (owner[key] !== null && owner[key] !== net) {
        kind[key] = CROSSING;
        return;
      }
      let pointKind = NODE;
      if (index > 0 && index < path.length - 1) {
        const [px, pz] = path[index - 1];
        const [nx, nz] = path[index + 1];
        if (pz === z && nz === z) pointKind = HORIZONTAL;
        if (px === x && nx === x) pointKind = VERTICAL;
      }
      if (owner[key] === net) pointKind = NODE;
      owner[key] = net;
      kind[key] = pointKind;
    });
    // A pad that already sits on its own net's wire needs no new wire.
    if (path.length > 1) wires.push({ net, points: simplify(path).map(([x, z]) => [x / 2, z / 2]) });
  };

  for (const bus of board.buses) {
    const path = [];
    for (let index = 0; index < bus.points.length - 1; index += 1) {
      const [startX, startZ] = bus.points[index].map((value) => value * 2);
      const [endX, endZ] = bus.points[index + 1].map((value) => value * 2);
      const steps = Math.max(Math.abs(endX - startX), Math.abs(endZ - startZ));
      for (let step = index === 0 ? 0 : 1; step <= steps; step += 1) {
        path.push([startX + Math.sign(endX - startX) * step, startZ + Math.sign(endZ - startZ) * step]);
      }
    }
    markPath(bus.net, path);
  }

  const passable = (net, key, target) => {
    if (padNet.has(key)) return padNet.get(key) === net && key === target;
    return owner[key] === null || owner[key] === net || kind[key] === HORIZONTAL || kind[key] === VERTICAL;
  };

  // Best cost per (point, arrival direction); direction -1 is stored in slot 4.
  const best = new Float64Array(width * height * 5);
  const search = (net, sources, target) => {
    best.fill(Infinity);
    const heap = new MinHeap();
    for (const key of sources) {
      best[key * 5 + 4] = 0;
      heap.push({ key, direction: -1, cost: 0, previous: null });
    }
    while (heap.size > 0) {
      const state = heap.pop();
      if (state.key === target) return state;
      const x = state.key % width;
      const z = Math.floor(state.key / width);
      const crossingHere = owner[state.key] !== null && owner[state.key] !== net;
      DIRECTIONS.forEach(([dx, dz], direction) => {
        if (crossingHere && direction !== state.direction) return;
        const nx = x + dx;
        const nz = z + dz;
        if (nx < 0 || nz < 0 || nx >= width || nz >= height) return;
        const key = keyOf(nx, nz);
        if (!passable(net, key, target)) return;
        let cost = state.cost + STEP_COST;
        if (state.direction !== -1 && direction !== state.direction) cost += TURN_COST;
        if (owner[key] !== null && owner[key] !== net) {
          if (key === target) return;
          const wireAxis = kind[key] === HORIZONTAL ? 0 : 1;
          const moveAxis = dz === 0 ? 0 : 1;
          if (wireAxis === moveAxis) return;
          cost += CROSS_COST;
        }
        const slot = key * 5 + direction;
        if (best[slot] <= cost) return;
        best[slot] = cost;
        heap.push({ key, direction, cost, previous: state });
      });
    }
    return null;
  };

  for (const { net, pads } of board.nets) {
    const tree = new Set();
    for (let key = 0; key < owner.length; key += 1) if (owner[key] === net && kind[key] !== CROSSING) tree.add(key);
    const remaining = pads.map(([column, row]) => keyOf(column * 2, row * 2));
    if (tree.size === 0) tree.add(remaining.shift());
    for (const target of remaining) {
      const found = search(net, tree, target);
      if (!found) {
        failures.push({ net, pad: [(target % width) / 2, Math.floor(target / width) / 2] });
        continue;
      }
      const path = [];
      for (let state = found; state; state = state.previous) path.unshift([state.key % width, Math.floor(state.key / width)]);
      markPath(net, path);
      for (const [x, z] of path) {
        const key = keyOf(x, z);
        if (owner[key] === net) tree.add(key);
      }
    }
  }
  return { wires, failures };
}

/** Keep only the end points and the corners of a right-angle path. */
function simplify(path) {
  if (path.length <= 2) return path;
  const result = [path[0]];
  for (let index = 1; index < path.length - 1; index += 1) {
    const [px, pz] = path[index - 1];
    const [x, z] = path[index];
    const [nx, nz] = path[index + 1];
    if ((px === x && x === nx) || (pz === z && z === nz)) continue;
    result.push(path[index]);
  }
  result.push(path[path.length - 1]);
  return result;
}
