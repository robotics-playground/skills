import '@fontsource/ibm-plex-sans/400.css';
import '@fontsource/ibm-plex-sans/500.css';
import '@fontsource/ibm-plex-sans/600.css';
import '@fontsource/ibm-plex-sans/700.css';
import '@fontsource/ibm-plex-mono/400.css';
import '@fontsource/ibm-plex-mono/500.css';
import './style.css';

import { icon, registerIcons } from '@core/icons.js';
import { bindKeys, isTyping } from '@core/keys.js';
import { ProgressStore, safeStorage } from '@core/progress.js';
import { writeRoute } from '@core/routeHash.js';
import { course, lessonById, lessons } from './data/course.js';
import { IsoView } from './iso/view.js';
import { readRoute } from './route.js';
import { markLines, renderCode } from './ui/code.js';
import { renderParagraphs, renderState, renderStepper } from './ui/panel.js';
import { createSearch } from './ui/search.js';
import { renderTree } from './ui/tree.js';

registerIcons({
  menu: 'M4 6h16 M4 12h16 M4 18h16',
  search: 'M11 11m-7 0a7 7 0 1 0 14 0a7 7 0 1 0-14 0 M16 16l5 5',
  moon: 'M20 14.5A8 8 0 0 1 9.5 4a8 8 0 1 0 10.5 10.5z',
  sun: 'M12 12m-4 0a4 4 0 1 0 8 0a4 4 0 1 0-8 0 M12 2v2 M12 20v2 M4.9 4.9l1.4 1.4 M17.7 17.7l1.4 1.4 M2 12h2 M20 12h2 M4.9 19.1l1.4-1.4 M17.7 6.3l1.4-1.4',
  code: 'M8 7l-5 5 5 5 M16 7l5 5-5 5 M14 4l-4 16',
  folder: 'M3 6h6l2 2h10v11H3z',
});

const $ = (id) => document.getElementById(id);
const storage = safeStorage();
const progress = new ProgressStore(course.storageKey);
const view = new IsoView($('diagram'));
const state = { lessonId: null, step: 0 };
const openChapters = new Set();

// ---------- theme (light / dark), saved per browser ----------
const THEME_KEY = `${course.storageKey}:theme`;
function readTheme() {
  try {
    const saved = storage?.getItem(THEME_KEY);
    if (saved === 'light' || saved === 'dark') return saved;
  } catch { /* blocked storage: use the system setting */ }
  return globalThis.matchMedia?.('(prefers-color-scheme: dark)').matches ? 'dark' : 'light';
}
function setTheme(theme) {
  document.documentElement.dataset.mode = theme;
  const button = $('theme-toggle');
  button.innerHTML = icon(theme === 'dark' ? 'sun' : 'moon', 18);
  button.setAttribute('aria-label', theme === 'dark' ? 'Switch to light theme' : 'Switch to dark theme');
  try { storage?.setItem(THEME_KEY, theme); } catch { /* keep for this page view */ }
}

// ---------- drawers (narrow screens) ----------
function setDrawer(name) {
  document.body.dataset.drawer = name ?? '';
  $('scrim').hidden = !name;
  $('open-tree').setAttribute('aria-expanded', String(name === 'tree'));
  $('m-open-side').setAttribute('aria-expanded', String(name === 'side'));
}

// ---------- render ----------
function currentLesson() {
  return lessonById(state.lessonId);
}

function drawTree() {
  renderTree($('tree-list'), {
    course, lessons, currentId: state.lessonId, progress, open: openChapters,
    onToggle: (id) => {
      if (openChapters.has(id)) openChapters.delete(id); else openChapters.add(id);
      drawTree();
    },
  });
  const done = progress.count(lessons.map((lesson) => lesson.id));
  $('progress-text').textContent = `${done} / ${lessons.length}`;
  $('progress-fill').style.width = `${(done / lessons.length) * 100}%`;
  $('progress-bar').setAttribute('aria-valuenow', String(done));
  $('progress-bar').setAttribute('aria-valuemax', String(lessons.length));
}

function showLesson(lesson) {
  $('lesson-title').textContent = lesson.title;
  $('chapter-num').textContent = lesson.chapter.number;
  $('chapter-name').textContent = lesson.chapter.title;
  $('lesson-of').textContent = `Lesson ${lesson.indexInChapter + 1} of ${lesson.chapter.lessons.length}`;
  $('lesson-icon').replaceChildren(IsoView.icon(lesson.icon));
  $('code-file').textContent = lesson.code.file;
  renderCode($('code'), lesson.code.text);
  view.fit(lesson.steps.map((step) => step.scene));
  openChapters.add(lesson.chapter.id);
  document.title = `${lesson.title} · ${course.title}`;
}

function nextTarget(lesson, step) {
  if (step < lesson.steps.length - 1) return { lesson, step: step + 1, label: `Next: ${lesson.steps[step + 1].title}` };
  const following = lessons[lesson.index + 1];
  return following ? { lesson: following, step: 0, label: `Next lesson: ${following.title}` } : null;
}

function showStep(lesson, index, { instant }) {
  const step = lesson.steps[index];
  const total = lesson.steps.length;
  view.show(step.scene, { instant });
  $('diagram').setAttribute('aria-label', `${lesson.title}, step ${index + 1}: ${step.title}`);
  $('step-of').textContent = `Step ${index + 1} / ${total}`;
  $('step-kind').textContent = step.kind;
  $('step-kind').dataset.kind = step.kind;
  $('step-title').textContent = step.title;
  renderParagraphs($('step-text'), step.text);
  $('step-notice').hidden = !step.notice;
  $('step-notice-text').textContent = step.notice ?? '';
  markLines($('code'), step.lines);
  $('state-title').textContent = step.state.title;
  renderState($('state-rows'), step.state.rows);
  renderStepper($('stepper'), lesson.steps, index, (i) => go(lesson.id, i));
  $('step-count').textContent = `Step ${index + 1} of ${total}`;
  $('m-step-of').textContent = `${index + 1} / ${total} · ${step.kind}`;
  $('m-step-title').textContent = step.title;

  const back = $('back');
  back.innerHTML = `${icon('arrowLeft', 16)}<span>Back</span>`;
  back.disabled = index === 0 && lesson.index === 0;
  $('m-back').disabled = back.disabled;
  const next = nextTarget(lesson, index);
  const nextButton = $('next');
  nextButton.innerHTML = next ? `<span>${next.label}</span>${icon('arrowRight', 16)}` : '<span>Course complete</span>';
  nextButton.disabled = !next;
  $('m-next').disabled = !next;

  // Progress: a lesson is done when every step was seen.
  const seen = progress.checklist(lesson.id);
  seen.set(step.id, true);
  if (lesson.steps.every((s) => seen.has(s.id))) progress.set(lesson.id, true);
}

function render({ instant = false } = {}) {
  const lesson = currentLesson();
  const lessonChanged = render.lessonId !== lesson.id;
  if (lessonChanged) showLesson(lesson);
  showStep(lesson, state.step, { instant: instant || lessonChanged });
  render.lessonId = lesson.id;
  drawTree();
  writeRoute([lesson.id, state.step + 1]);
}

/** Go to a lesson and 0-based step. */
function go(lessonId, step) {
  const lesson = lessonById(lessonId) ?? lessons[0];
  state.lessonId = lesson.id;
  state.step = Math.max(0, Math.min(lesson.steps.length - 1, step));
  render();
}

function forward() {
  const lesson = currentLesson();
  const next = nextTarget(lesson, state.step);
  if (next) go(next.lesson.id, next.step);
}

function backward() {
  const lesson = currentLesson();
  if (state.step > 0) go(lesson.id, state.step - 1);
  else if (lesson.index > 0) {
    const previous = lessons[lesson.index - 1];
    go(previous.id, previous.steps.length - 1);
  }
}

// ---------- static chrome ----------
function chrome() {
  $('brand-mark').append(IsoView.icon({ nodes: [
    { id: 'a', at: [0, 0, 0], size: [1, 1, 1], tone: 'ink' },
    { id: 'b', at: [1.15, 0, 0], size: [1, 1, 1], tone: 'active', hatch: true },
    { id: 'c', at: [0, 0, 1.15], size: [1, 1, 1] },
  ] }, 'brand-icon'));
  const [first, ...rest] = course.title.split(' in ');
  $('brand-name').innerHTML = rest.length ? `${first} <b>in ${rest.join(' in ')}</b>` : course.title;
  $('open-tree').innerHTML = icon('menu', 20);
  $('search-icon').innerHTML = icon('search', 16);
  $('search-field-icon').innerHTML = icon('search', 18);
  $('tree-icon').innerHTML = icon('folder', 18);
  $('code-icon').innerHTML = icon('code', 16);
  $('close-side').innerHTML = icon('close', 18);
  $('m-back').innerHTML = icon('arrowLeft', 18);
  $('m-next').innerHTML = icon('arrowRight', 18);
  $('tree-count').textContent = `${lessons.length} lessons`;
}

function wire() {
  const search = createSearch({
    root: $('search'), input: $('search-input'), list: $('search-results'), lessons,
    onPick: (lessonId, step) => { setDrawer(null); go(lessonId, step); },
  });
  $('search-open').addEventListener('click', search.open);
  $('theme-toggle').addEventListener('click', () => setTheme(document.documentElement.dataset.mode === 'dark' ? 'light' : 'dark'));
  $('back').addEventListener('click', backward);
  $('next').addEventListener('click', forward);
  $('m-back').addEventListener('click', backward);
  $('m-next').addEventListener('click', forward);
  $('open-tree').addEventListener('click', () => setDrawer(document.body.dataset.drawer === 'tree' ? null : 'tree'));
  $('m-open-side').addEventListener('click', () => setDrawer('side'));
  $('close-side').addEventListener('click', () => setDrawer(null));
  $('scrim').addEventListener('click', () => setDrawer(null));
  $('brand').addEventListener('click', (event) => { event.preventDefault(); go(lessons[0].id, 0); });
  $('tree-list').addEventListener('click', (event) => {
    const link = event.target.closest('a[data-lesson]');
    if (!link) return;
    event.preventDefault();
    setDrawer(null);
    go(link.dataset.lesson, 0);
  });

  bindKeys({
    arrowright: forward,
    arrowleft: backward,
    '/': search.open,
    escape: () => setDrawer(null),
  });
  // ⌘K / Ctrl+K (bindKeys leaves modifier shortcuts to the browser, so this one is separate).
  window.addEventListener('keydown', (event) => {
    if ((event.metaKey || event.ctrlKey) && event.key.toLowerCase() === 'k' && !isTyping(event)) {
      event.preventDefault();
      if (search.isOpen()) search.close(); else search.open();
    }
  });
  // A hash typed or pasted by the user (writeRoute itself never fires hashchange).
  window.addEventListener('hashchange', () => {
    const route = readRoute(location.hash, lessons);
    go(route.lessonId, route.step);
  });
}

setTheme(readTheme());
chrome();
wire();
const start = readRoute(location.hash, lessons);
state.lessonId = start.lessonId;
state.step = start.step;
render({ instant: true });
