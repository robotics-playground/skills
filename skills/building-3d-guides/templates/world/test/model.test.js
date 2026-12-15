import { describe, expect, it } from 'vitest';
import * as MODEL from '../src/data/model.js';
import { buildGraph, cellOf, charAt, findPath, keyOf, reachable } from '../src/sim/grid.js';
import { createWorld } from '../src/sim/fleetSim.js';

const { MAP, ZONES, ROBOTS, SITES } = MODEL;
const world = createWorld();
const LETTER = { rack: 'R', station: 'P', conveyor: 'K', staging: 'S', charger: ['C', 'T'], home: 'H' };

const footprint = (zone) => {
  const cells = [];
  for (let dc = 0; dc < zone.size[0]; dc += 1) for (let dr = 0; dr < zone.size[1]; dr += 1) cells.push([zone.at[0] + dc, zone.at[1] + dr]);
  return cells;
};
const touches = (zone, [col, row]) => footprint(zone).some(([c, r]) => Math.abs(c - col) + Math.abs(r - row) === 1);

describe('world map and zones', () => {
  it('every row has the same width', () => {
    expect(new Set(MAP.map((row) => row.length))).toEqual(new Set([MODEL.MAP_WIDTH]));
  });

  it('zone ids are unique and every zone footprint is drawn with its letter', () => {
    expect(new Set(ZONES.map((zone) => zone.id)).size).toBe(ZONES.length);
    for (const zone of ZONES) {
      const letters = [LETTER[zone.kind]].flat();
      for (const [col, row] of footprint(zone)) expect(letters, `${zone.id} at ${col}/${row}`).toContain(charAt(MAP, col, row));
    }
  });

  it('every zone letter on the map belongs to a zone', () => {
    const covered = new Set(ZONES.flatMap((zone) => footprint(zone).map(([c, r]) => `${c},${r}`)));
    MAP.forEach((row, r) => [...row].forEach((char, c) => {
      if ('RPKSCHT'.includes(char)) expect(covered.has(`${c},${r}`), `${char} at ${c}/${r}`).toBe(true);
    }));
  });

  it('access cells are lane (or road) cells next to the zone', () => {
    for (const zone of ZONES) {
      if (zone.access) {
        expect(world.graph.lanes.has(keyOf(...zone.access, world.graph.width)) || world.graph.road.has(keyOf(...zone.access, world.graph.width)), zone.id).toBe(true);
        expect(touches(zone, zone.access), `${zone.id} access touches it`).toBe(true);
      }
      if (zone.roadAccess) {
        expect(world.graph.road.has(keyOf(...zone.roadAccess, world.graph.width)), zone.id).toBe(true);
        expect(touches(zone, zone.roadAccess), zone.id).toBe(true);
      }
    }
  });

  it('every zone lies inside its site', () => {
    for (const zone of ZONES.filter((candidate) => candidate.id[0] !== 'Y')) {
      const site = SITES.find((candidate) => candidate.id === zone.site);
      for (const [col, row] of footprint(zone)) {
        expect(col >= site.cols[0] && col <= site.cols[1] && row >= site.rows[0] && row <= site.rows[1], `${zone.id} in ${site.id}`).toBe(true);
      }
    }
  });

  it('the lanes of each site are one strongly connected one-way network', () => {
    for (const site of SITES) {
      const lanes = [...world.graph.lanes].filter((key) => {
        const [col] = cellOf(key, world.graph);
        return col >= site.cols[0] && col <= site.cols[1];
      });
      for (const start of lanes) {
        const seen = reachable(world.graph, start);
        for (const other of lanes) expect(seen.has(other), `${site.id}: ${cellOf(start, world.graph)} -> ${cellOf(other, world.graph)}`).toBe(true);
      }
    }
  });

  it('every robot has its own home, and every zone it works at can be reached from it', () => {
    expect(new Set(ROBOTS.map((robot) => robot.home)).size).toBe(ROBOTS.length);
    for (const robot of ROBOTS) {
      const home = world.key(world.zones.get(robot.home).at);
      const targets = ZONES.filter((zone) => (robot.kind === 'tugger' ? zone.roadAccess : zone.site === robot.site && zone.access && zone.serves !== 'tugger'));
      for (const zone of targets) expect(findPath(world.graph, home, world.accessKey(zone, robot.kind)), `${robot.id} -> ${zone.id}`).not.toBeNull();
    }
  });
});

describe('path finding', () => {
  const graph = buildGraph(['+>>+', '^  v', '+<<+']);
  const key = (c, r) => keyOf(c, r, graph.width);

  it('follows one-way lanes', () => {
    // From the top-left corner to the one right of it is one step; back again needs the full loop.
    expect(findPath(graph, key(0, 0), key(1, 0))).toEqual([key(1, 0)]);
    expect(findPath(graph, key(1, 0), key(0, 0))).toHaveLength(9);
  });

  it('never drives through a spur unless it is the goal', () => {
    const withSpur = buildGraph(['+>>+', '^ Cv', '+<<+'], [[[2, 1], [2, 0]]]);
    const k = (c, r) => keyOf(c, r, withSpur.width);
    expect(findPath(withSpur, k(1, 0), k(3, 2))).not.toContain(k(2, 1));
    expect(findPath(withSpur, k(1, 0), k(2, 1))).toEqual([k(2, 0), k(2, 1)]);
  });
});
