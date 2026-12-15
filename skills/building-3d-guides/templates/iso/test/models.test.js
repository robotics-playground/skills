import { describe, expect, it } from 'vitest';
import { composeChain, fibonacciRun } from '../src/data/models.js';
import { executorRuns } from '../src/data/lessons/executors.js';
import { FRAMES } from '../src/data/lessons/tf.js';

const overlaps = (runs) => runs.some((a) => runs.some((b) => a !== b && a.start < b.end && b.start < a.end));

describe('executor timeline', () => {
  it('one thread never overlaps callbacks and makes the timer late', () => {
    const runs = executorRuns({ threads: 1, sameGroup: true });
    expect(overlaps(runs)).toBe(false);
    expect(Math.max(...runs.map((run) => run.late))).toBeGreaterThan(0);
  });

  it('two threads with one mutually exclusive group still never overlap', () => {
    expect(overlaps(executorRuns({ threads: 2, sameGroup: true }))).toBe(false);
  });

  it('two groups overlap and keep the timer on time', () => {
    const runs = executorRuns({ threads: 2, sameGroup: false });
    expect(overlaps(runs)).toBe(true);
    expect(runs.filter((run) => run.source === 'control').every((run) => run.late === 0)).toBe(true);
  });
});

describe('tf and actions', () => {
  it('chains laser → base_link → odom → map and adds the offsets', () => {
    const { chain, translation } = composeChain(FRAMES, 'laser', 'map');
    expect(chain).toEqual(['laser', 'base_link', 'odom', 'map']);
    expect(translation).toEqual([3.1, 1.3, 0.3]);
  });

  it('computes Fibonacci feedback like the server loop', () => {
    expect(fibonacciRun(5)).toEqual({ feedback: [[0, 1, 1], [0, 1, 1, 2], [0, 1, 1, 2, 3], [0, 1, 1, 2, 3, 5]], result: [0, 1, 1, 2, 3, 5] });
  });
});
