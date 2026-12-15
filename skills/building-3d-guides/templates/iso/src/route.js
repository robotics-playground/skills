// Address of a view: `#/<lesson id>/<step number from 1>`. Pure parts tested in test/route.test.js.
import { formatRoute, parseRoute } from '@core/routeHash.js';

/** { lessonId, step } (step is 0-based) from a hash; unknown lessons fall back to the first, steps are clamped. */
export function readRoute(hash, lessons) {
  const [id, stepText] = parseRoute(hash);
  const lesson = lessons.find((entry) => entry.id === id) ?? lessons[0];
  const number = Number.parseInt(stepText ?? '1', 10);
  const step = Math.min(lesson.steps.length - 1, Math.max(0, (Number.isFinite(number) ? number : 1) - 1));
  return { lessonId: lesson.id, step };
}

/** Hash for a lesson and a 0-based step. */
export function routeHash(lessonId, step) {
  return formatRoute([lessonId, step + 1]);
}
