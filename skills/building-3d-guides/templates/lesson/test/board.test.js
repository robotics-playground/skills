import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { buildLayout, COLUMNS, ROWS } from '../src/board/layout.js';

// The expected board comes from docs/wiring.md, written by hand, independent of the layout code.
const wiring = readFileSync(new URL('../docs/wiring.md', import.meta.url), 'utf8').replace(/\r\n/g, '\n');
const section = (heading) => wiring.split(heading)[1].split('\n## ')[0];
const tableRows = (text) => text.split('\n').filter((line) => line.startsWith('| ') && !line.startsWith('| Ref') && !line.startsWith('| Net') && !line.startsWith('|---'))
  .map((line) => line.split('|').slice(1, -1).map((cell) => cell.trim()));

// Layout pin names to doc pin names: resistor lead a (back) = 1, b (front) = 2.
const docPin = (part, pin) => (part.type === 'resistor' ? { a: '1', b: '2' }[pin] : pin);

const layout = buildLayout();

describe('board layout against docs/wiring.md', () => {
  it('assigns every pin the net from the net table', () => {
    const expected = Object.fromEntries(tableRows(section('## 3. Net table')).map(([net, pins]) => [net, pins.split(',').map((pin) => pin.trim()).sort()]));
    const actual = {};
    for (const part of layout.parts) {
      for (const [pin, net] of Object.entries(part.nets)) if (net) (actual[net] ??= []).push(`${part.ref}.${docPin(part, pin)}`);
    }
    for (const net of Object.keys({ ...expected, ...actual })) expect((actual[net] ?? []).sort(), net).toEqual(expected[net] ?? []);
  });

  it('puts every part in the holes of the placement table (1-based)', () => {
    const rows = tableRows(section('## 2. Board placement'));
    expect(rows.map(([ref]) => ref).sort()).toEqual(layout.parts.map((part) => part.ref).sort());
    for (const [ref, , holes] of rows) {
      const part = layout.parts.find((entry) => entry.ref === ref);
      const actual = Object.values(part.pins).map(([column, row]) => `${column + 1},${row + 1}`).sort();
      expect(actual, ref).toEqual(holes.split(/\s+/).sort());
    }
  });
});

describe('board layout geometry', () => {
  it('puts every pin in its own hole inside the board', () => {
    const seen = new Map();
    for (const part of layout.parts) {
      for (const [pin, [column, row]] of Object.entries(part.pins)) {
        expect(column >= 0 && column < COLUMNS && row >= 0 && row < ROWS, `${part.ref}.${pin}`).toBe(true);
        const key = `${column},${row}`;
        expect(seen.get(key), `${part.ref}.${pin} shares hole ${key}`).toBeUndefined();
        seen.set(key, `${part.ref}.${pin}`);
      }
    }
  });

  it('has no two part bodies on top of each other', () => {
    const bodies = layout.parts.filter((part) => part.body);
    for (let first = 0; first < bodies.length; first += 1) {
      for (let second = first + 1; second < bodies.length; second += 1) {
        const a = bodies[first].body;
        const b = bodies[second].body;
        const overlap = a.column[0] < b.column[1] && b.column[0] < a.column[1] && a.row[0] < b.row[1] && b.row[0] < a.row[1];
        expect(overlap, `${bodies[first].ref} overlaps ${bodies[second].ref}`).toBe(false);
      }
    }
  });

  it('routes every net with no failure, also for the partial board of the channel lesson', () => {
    expect(layout.failures).toEqual([]);
    expect(buildLayout({ channels: [1], power: false }).failures).toEqual([]);
  });

  it('connects all pads of each net, and wires never touch another net', () => {
    // Wires run on a half-hole grid: cell = coordinate x 2.
    const owner = new Map();
    const crossings = new Set();
    const cellsByNet = new Map();
    for (const wire of [...layout.buses, ...layout.wires]) {
      for (let index = 0; index < wire.points.length - 1; index += 1) {
        const [x0, z0] = wire.points[index].map((value) => value * 2);
        const [x1, z1] = wire.points[index + 1].map((value) => value * 2);
        expect(x0 === x1 || z0 === z1, `${wire.net} segment is not straight`).toBe(true);
        const steps = Math.max(Math.abs(x1 - x0), Math.abs(z1 - z0));
        for (let step = 0; step <= steps; step += 1) {
          const cell = `${x0 + Math.sign(x1 - x0) * step},${z0 + Math.sign(z1 - z0) * step}`;
          if (owner.has(cell) && owner.get(cell) !== wire.net) crossings.add(cell); else owner.set(cell, wire.net);
          if (!cellsByNet.has(wire.net)) cellsByNet.set(wire.net, new Set());
          cellsByNet.get(wire.net).add(cell);
        }
      }
    }
    const padNet = new Map();
    for (const part of layout.parts) {
      for (const [pin, [column, row]] of Object.entries(part.pins)) padNet.set(`${column * 2},${row * 2}`, part.nets[pin]);
    }
    for (const [net, cells] of cellsByNet) {
      for (const cell of cells) if (padNet.has(cell)) expect(padNet.get(cell), `${net} wire touches pad ${cell}`).toBe(net);
      const pads = [...padNet.entries()].filter(([, name]) => name === net).map(([cell]) => cell);
      const start = pads[0] ?? [...cells][0];
      const reached = new Set([start]);
      const queue = [start];
      while (queue.length) {
        const [x, z] = queue.shift().split(',').map(Number);
        for (const [dx, dz] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
          const next = `${x + dx},${z + dz}`;
          if (cells.has(next) && !reached.has(next)) {
            reached.add(next);
            queue.push(next);
          }
        }
      }
      for (const pad of pads) expect(reached.has(pad), `${net} pad ${pad} not connected`).toBe(true);
    }
    for (const cell of crossings) expect(padNet.has(cell), `crossing on a pad ${cell}`).toBe(false);
  });
});
