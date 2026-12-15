// Search over lessons and steps. Index and ranking are pure; the modal wires them to the DOM.
import { esc } from '../iso/primitives.js';

/** Entries { lessonId, step (0-based | null), title, context, haystack } for every lesson and step. Pure. */
export function buildIndex(lessons) {
  const entries = [];
  for (const lesson of lessons) {
    entries.push({ lessonId: lesson.id, step: null, title: lesson.title, context: `${lesson.chapter.number} ${lesson.chapter.title}`, haystack: `${lesson.title} ${lesson.summary}`.toLowerCase() });
    lesson.steps.forEach((step, index) => {
      entries.push({ lessonId: lesson.id, step: index, title: step.title, context: `${lesson.title} · step ${index + 1}`, haystack: `${step.title} ${step.text.join(' ')} ${step.notice ?? ''}`.toLowerCase() });
    });
  }
  return entries;
}

/** Entries matching every word of `query`; title hits first. Pure. */
export function searchIndex(index, query, limit = 12) {
  const words = query.toLowerCase().split(/\s+/).filter(Boolean);
  if (!words.length) return index.filter((entry) => entry.step === null).slice(0, limit);
  return index
    .filter((entry) => words.every((word) => entry.haystack.includes(word)))
    .map((entry) => ({ entry, score: words.filter((word) => entry.title.toLowerCase().includes(word)).length * 2 + (entry.step === null ? 1 : 0) }))
    .sort((a, b) => b.score - a.score)
    .slice(0, limit)
    .map(({ entry }) => entry);
}

/** Search modal. onPick(lessonId, step). Returns { open, close, isOpen }. */
export function createSearch({ root, input, list, lessons, onPick }) {
  const index = buildIndex(lessons);
  let results = [];
  let cursor = 0;
  let lastFocus = null;

  const draw = () => {
    results = searchIndex(index, input.value);
    cursor = Math.min(cursor, Math.max(0, results.length - 1));
    list.innerHTML = results.length
      ? results.map((entry, i) => `<li role="option" aria-selected="${i === cursor}" data-i="${i}" class="${i === cursor ? 'on' : ''}"><span class="r-title">${esc(entry.title)}</span><span class="r-context">${esc(entry.context)}</span></li>`).join('')
      : '<li class="empty">No match. Try "queue", "frame" or "thread".</li>';
  };
  const pick = (i) => {
    const entry = results[i];
    if (!entry) return;
    close();
    onPick(entry.lessonId, entry.step ?? 0);
  };
  function open() {
    lastFocus = document.activeElement;
    root.hidden = false;
    input.value = '';
    cursor = 0;
    draw();
    input.focus();
  }
  function close() {
    root.hidden = true;
    lastFocus?.focus?.();
  }
  input.addEventListener('input', () => { cursor = 0; draw(); });
  input.addEventListener('keydown', (event) => {
    if (event.key === 'ArrowDown') { cursor = Math.min(results.length - 1, cursor + 1); draw(); event.preventDefault(); }
    if (event.key === 'ArrowUp') { cursor = Math.max(0, cursor - 1); draw(); event.preventDefault(); }
    if (event.key === 'Enter') { pick(cursor); event.preventDefault(); }
    if (event.key === 'Escape') { close(); event.preventDefault(); }
  });
  list.addEventListener('click', (event) => {
    const item = event.target.closest('li[data-i]');
    if (item) pick(Number(item.dataset.i));
  });
  root.addEventListener('click', (event) => { if (event.target === root) close(); });
  return { open, close, isOpen: () => !root.hidden };
}
