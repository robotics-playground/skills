import { describe, expect, it } from 'vitest';
import { lessons } from '../src/data/course.js';
import { readRoute, routeHash } from '../src/route.js';

describe('URL route', () => {
  it('round-trips every lesson and step', () => {
    for (const lesson of lessons) {
      for (let step = 0; step < lesson.steps.length; step += 1) {
        const hash = routeHash(lesson.id, step);
        expect(hash).toBe(`#/${lesson.id}/${step + 1}`);
        expect(readRoute(hash, lessons)).toEqual({ lessonId: lesson.id, step });
      }
    }
  });

  it('falls back to the first lesson and clamps the step', () => {
    expect(readRoute('', lessons)).toEqual({ lessonId: lessons[0].id, step: 0 });
    expect(readRoute('#/nope/3', lessons)).toEqual({ lessonId: lessons[0].id, step: 2 });
    expect(readRoute(`#/${lessons[1].id}/99`, lessons)).toEqual({ lessonId: lessons[1].id, step: lessons[1].steps.length - 1 });
    expect(readRoute(`#/${lessons[1].id}/x`, lessons).step).toBe(0);
  });
});
