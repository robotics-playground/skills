import { describe, expect, it } from 'vitest';
import { course, lessons } from '../src/data/course.js';
import { simulateQueue } from '../src/data/models.js';
import { QOS } from '../src/data/lessons/qos.js';
import { validateLesson } from '../src/data/validate.js';
import { resolveScene } from '../src/iso/scene.js';

describe('course data', () => {
  it('has two chapters and six lessons with unique ids', () => {
    expect(course.chapters).toHaveLength(2);
    expect(lessons).toHaveLength(6);
    expect(new Set(lessons.map((lesson) => lesson.id)).size).toBe(lessons.length);
  });

  for (const lesson of lessons) {
    it(`${lesson.id}: every step is valid (ids exist, code ranges inside the snippet)`, () => {
      expect(validateLesson(lesson)).toEqual([]);
    });
  }

  it('every step scene resolves to drawables with finite numbers', () => {
    for (const lesson of lessons) {
      for (const step of lesson.steps) {
        for (const item of resolveScene(step.scene)) {
          for (const key of ['x', 'y', 'z', 'w', 'd', 'h', 'x2', 'y2', 'z2']) {
            if (item[key] !== undefined) expect(Number.isFinite(item[key]), `${lesson.id}/${step.id}/${item.id}.${key}`).toBe(true);
          }
        }
      }
    }
  });

  it('the validator reports broken references', () => {
    const broken = structuredClone(lessons[0]);
    broken.steps[1].scene.edges.push({ id: 'bad', from: 'talker', to: 'ghost' });
    broken.steps[1].lines.push([1, 999]);
    broken.steps[1].scene.highlight.push('nope');
    const problems = validateLesson(broken).join('\n');
    expect(problems).toContain('missing node "ghost"');
    expect(problems).toContain('outside 1..');
    expect(problems).toContain('highlight of missing id "nope"');
  });
});

describe('QoS queue', () => {
  // Independent count: the callback takes its first message at 1/P s and then one every 1/S s, so by T it has
  // taken floor((T - 1/P)·S) + 1. Everything sent and neither taken nor still waiting (depth) was dropped.
  const expectedDrops = ({ publishHz: P, takeHz: S, depth, seconds: T }) => {
    const sent = Math.floor(P * T + 1e-9);
    if (sent === 0) return 0;
    const taken = Math.min(sent, Math.floor((T - 1 / P) * S + 1e-9) + 1);
    return Math.max(0, sent - taken - depth);
  };

  it('each QoS step shows the dropped count that depth and rates give', () => {
    const qos = lessons.find((lesson) => lesson.id === 'qos');
    const checked = qos.steps.filter((step) => step.sim && typeof step.state.rows.find((row) => row.id === 'dropped')?.value === 'number');
    expect(checked.length).toBeGreaterThanOrEqual(3);
    for (const step of checked) {
      const shown = step.state.rows.find((row) => row.id === 'dropped').value;
      expect(shown, step.id).toBe(expectedDrops(step.sim));
      expect(step.sim).toMatchObject(QOS);
    }
    const answer = qos.steps.find((step) => step.id === 'answer');
    expect(answer.title).toBe(`${expectedDrops(answer.sim)} messages dropped`);
  });

  it('simulation matches the formula over many rates and depths (fast publisher)', () => {
    for (const P of [5, 10, 20]) for (const S of [1, 2, 4]) for (const depth of [1, 3, 5, 10]) for (const T of [1, 2, 3]) {
      if (P <= S) continue;
      const params = { publishHz: P, takeHz: S, depth, seconds: T };
      const sim = simulateQueue(params);
      expect(sim.dropped, JSON.stringify(params)).toBe(expectedDrops(params));
      expect(sim.published).toBe(P * T);
      expect(sim.queue.length).toBeLessThanOrEqual(depth);
    }
  });

  it('KEEP_ALL never drops and a fast callback never drops', () => {
    expect(simulateQueue({ publishHz: 10, takeHz: 4, depth: 5, seconds: 2, keepAll: true }).dropped).toBe(0);
    expect(simulateQueue({ publishHz: 4, takeHz: 10, depth: 1, seconds: 3 }).dropped).toBe(0);
  });
});
