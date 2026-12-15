import '@fontsource/barlow/400.css';
import '@fontsource/barlow/600.css';
import '@fontsource/barlow-semi-condensed/500.css';
import '@fontsource/barlow-semi-condensed/600.css';
import '@fontsource/barlow-semi-condensed/700.css';
import '@fontsource/jetbrains-mono/400.css';
import '@fontsource/jetbrains-mono/700.css';
import '@fontsource/oswald/500.css';
import '@fontsource/oswald/600.css';
import '@fontsource/oswald/700.css';
import '@core/core.css';
import './style.css';

import * as THREE from 'three';
import { Assembly } from '@core/assembly.js';
import { Callouts } from '@core/callouts.js';
import { Cutaway, sectionPlane } from '@core/cutaway.js';
import { icon } from '@core/icons.js';
import { bindKeys } from '@core/keys.js';
import { setLook } from '@core/materials.js';
import { findAncestor } from '@core/part.js';
import { createPlaybar } from '@core/playbar.js';
import { Playback } from '@core/playback.js';
import { ProgressStore } from '@core/progress.js';
import { attachQuality } from '@core/quality.js';
import { Selection } from '@core/selection.js';
import { Stage } from '@core/stage.js';
import { applyTheme, DEFAULT_THEME, getTheme, readThemeParam, withThree } from '@core/themes.js';
import { formatHash, queryParam, readUrlState, writeUrlState } from '@core/urlState.js';
import { GUIDE } from './data/guide.js';
import { lessons } from './data/lessons.js';
import { lessonSteps } from './data/parts.js';
import { Simulation } from './sim/simulation.js';
import { loadMachineModel } from './three/machineModel.js';
import { buildScene } from './three/scenes.js';
import { lessonsPage, partsPage, referencePage } from './ui/pages.js';
import { LessonPanel } from './ui/panel.js';
import { schematicSvg } from './ui/schematics.js';
import { TryPanel } from './ui/tryPanel.js';

const element = (id) => document.getElementById(id);
const THUMBNAIL_SIZE = [240, 150];
const NAV = { home: ['home', 'Home'], lessons: ['book', 'Lessons'], parts: ['list', 'Parts'], reference: ['info', 'Reference'] };
// Shareable view: #<lesson>&step=<n>&explode=1 (core urlState).
const URL_SCHEMA = {
  lesson: { type: 'string', default: lessons[0].id, primary: true },
  step: { type: 'int', default: 0 },
  explode: { type: 'bool', default: false },
};

function fillStaticTexts() {
  const brand = `LEARN <span>${GUIDE.name}</span>`;
  element('brand-title').innerHTML = brand;
  element('loader-title').innerHTML = brand;
  element('brand-tagline').textContent = GUIDE.tagline;
  element('progress-label').textContent = GUIDE.category;
  element('progress-facts').innerHTML = GUIDE.facts.map((fact) => `<span>${fact}</span>`).join('');
  element('nav-foot').innerHTML = GUIDE.footer.join('<br />');
  element('nav-logo').innerHTML = icon(GUIDE.logoIcon, 40);
  element('loader-logo').innerHTML = icon(GUIDE.logoIcon, 52);
  element('progress-icon').innerHTML = icon('book', 34);
  element('overlay-close').innerHTML = icon('close');
  element('strip-prev').innerHTML = icon('chevronLeft', 18);
  element('strip-next').innerHTML = icon('chevronRight', 18);
  element('minimap-toggle').innerHTML = icon('expand', 14);
  for (const button of document.querySelectorAll('.nav-item')) {
    const [iconName, label] = NAV[button.dataset.page];
    button.innerHTML = `${icon(iconName, 24)}<span>${label}</span>`;
  }
  element('toolbar').innerHTML = [
    ['rotateLeft', 'Rotate left (Q)', 'rotate-left'], ['rotateRight', 'Rotate right (R)', 'rotate-right'], 'sep',
    ['minus', 'Zoom out', 'zoom-out'], ['plus', 'Zoom in', 'zoom-in'], 'sep',
    ['reset', 'Reset view', 'reset'], ['labels', 'Show or hide labels', 'labels'], ['explode', 'Exploded view (E)', 'explode'],
    ['xray', 'X-ray: see the wires under the board', 'xray'], ['flip', 'Flip: view from below / above (or right-drag under the board)', 'flip'],
  ].map((entry) => (entry === 'sep' ? '<span class="sep"></span>' : `<button data-tool="${entry[2]}" title="${entry[1]}" aria-label="${entry[1]}">${icon(entry[0], 18)}</button>`)).join('');
}

const nextFrame = () => new Promise((resolve) => requestAnimationFrame(resolve));

// Themes the style picker offers (GUIDE.themes); the guide's own theme is always one of them.
const OFFERED = [...new Set([GUIDE.theme ?? DEFAULT_THEME, ...(GUIDE.themes ?? [])])];

/** Theme by id, with `?look=toon|physical` overriding only its material look. */
function themeFor(id) {
  const theme = getTheme(id);
  const look = queryParam('look');
  return ['toon', 'physical'].includes(look) ? withThree(theme, { look }) : theme;
}

const loadFonts = (theme) => Promise.all([
  document.fonts.load(`600 16px "${theme.fonts.heading}"`),
  document.fonts.load(`700 16px "${theme.fonts.heading}"`),
  document.fonts.load(`400 16px "${theme.fonts.body}"`),
  document.fonts.load(`700 16px "${theme.fonts.mono}"`),
]);

/** Keep the theme in the address (?theme=) without a history entry; the hash (lesson, step) stays. */
function writeThemeParam(id) {
  try {
    const url = new URL(location.href);
    url.searchParams.set('theme', id);
    history.replaceState(history.state, '', url);
  } catch {
    // Sandboxed frames can block history; the switch still works.
  }
}

async function start() {
  // Theme from src/data/guide.js; `?theme=<id>` previews another one. CSS and material look before any part is built.
  let theme = applyTheme(themeFor(readThemeParam(location.search, GUIDE.theme ?? DEFAULT_THEME, OFFERED)), { root: document.documentElement });
  fillStaticTexts();
  const picker = element('theme-picker');
  picker.innerHTML = OFFERED.map((id) => `<option value="${id}" title="${getTheme(id).name}">${getTheme(id).short ?? getTheme(id).name}</option>`).join('');
  picker.value = theme.id;
  picker.parentElement.hidden = OFFERED.length < 2;
  await loadFonts(theme);

  const simulation = new Simulation();
  const progress = new ProgressStore(GUIDE.storageKey);
  const viewport = element('viewport');
  const stage = new Stage(element('stage'), { look: theme.three.look, camera: GUIDE.camera, keys: { rotateLeft: 'q', rotateRight: 'r', pan: true } });
  applyTheme(theme, { stage }); // lights, tone mapping, environment, outline colour, floor
  attachQuality(stage);
  const callouts = new Callouts(viewport, element('callouts'), element('leaders'), stage, { palette: theme.callouts, avoid: [element('minimap')] });
  const selection = new Selection(stage, { overlay: element('selection'), tooltip: element('tooltip') });
  const tryPanel = new TryPanel(element('try'), simulation);
  const playback = new Playback();
  createPlaybar(element('playbar'), playback);

  const assets = { machine: await loadMachineModel() };
  const contents = new Map();
  const thumbnails = new Map();
  /** Build every lesson scene and its card thumbnail. `onLesson(index)` between lessons (loader progress). */
  async function buildContents(onLesson) {
    contents.clear();
    thumbnails.clear();
    for (const [index, lesson] of lessons.entries()) {
      const content = buildScene(lesson.id, simulation, assets);
      contents.set(lesson.id, content);
      thumbnails.set(lesson.id, stage.thumbnail(content, ...THUMBNAIL_SIZE));
      if (onLesson) await onLesson(index);
    }
  }
  await buildContents(async (index) => {
    element('loader-fill').style.width = `${((index + 1) / lessons.length) * 100}%`;
    element('loader-text').textContent = `DRAWING THE LESSONS · ${index + 1} / ${lessons.length}`;
    await nextFrame();
  });

  const current = { lesson: null, content: null, assembly: null, dirty: true, section: null };
  const objectsFor = (keys) => keys.flatMap((key) => current.content?.objects(key) ?? []);

  const updateProgress = () => {
    const count = progress.count(lessons.map((lesson) => lesson.id));
    element('progress-count').textContent = `${count}/${lessons.length}`;
    element('bar-fill').style.width = `${(count / lessons.length) * 100}%`;
    for (const check of document.querySelectorAll('.card .check')) {
      const done = progress.has(check.dataset.lesson);
      check.classList.toggle('done', done);
      check.innerHTML = done ? icon('check', 11) : '';
    }
  };
  const saveUrl = () => writeUrlState({ lesson: current.lesson.id, step: playback.index, explode: current.content.exploder.exploded }, URL_SCHEMA);

  const panel = new LessonPanel(element('tabs'), element('panel-body'), element('try'), {
    progress,
    lessons,
    onProgress: updateProgress,
    onHover: (keys) => {
      const objects = keys ? objectsFor(keys) : [];
      selection.isolate(objects.length ? objects : null);
      callouts.highlight(keys ?? []);
    },
    onStep: (index) => {
      playback.seek(index, 0);
      playback.play();
    },
    onGoto: (lessonId, stepIndex) => { location.hash = formatHash({ lesson: lessonId, step: stepIndex, explode: false }, URL_SCHEMA); },
    onCardClosed: () => selection.select(null, { silent: true }),
  });

  playback.on('change', () => {
    current.dirty = true;
    panel.setStep(playback.index, playback.progress);
  });
  playback.on('step', () => saveUrl());
  playback.on('complete', (index) => panel.tickStep(index));

  selection.onSelect((object) => {
    if (!object) {
      panel.closeCard();
      return;
    }
    const owner = findAncestor(object, (candidate) => Boolean(candidate.userData.ref));
    if (owner && owner !== object) selection.select(owner, { silent: true });
    panel.showPart(owner?.userData.ref ?? null, object.userData.label);
  });

  const fillStrip = () => {
    element('strip-cards').innerHTML = lessons.map((lesson, index) => `
      <button class="card" data-lesson="${lesson.id}"><img src="${thumbnails.get(lesson.id)}" alt="" />
      <span>${index + 1}. ${lesson.title}</span><i class="check" data-lesson="${lesson.id}"></i></button>`).join('');
  };
  fillStrip();

  /**
   * Section view (core cutaway.js) for a lesson with `section: { keys, normal }` when the theme asks for sections
   * (cutaway-textbook): one plane through the centre of those groups, cut faces capped and hatched.
   */
  function applySection(lesson, content) {
    current.section?.enable(false);
    current.section = null;
    if (!theme.scene?.sections || !lesson.section) return;
    const targets = lesson.section.keys.flatMap((key) => content.objects(key));
    if (targets.length === 0) return;
    content.root.updateMatrixWorld(true);
    const box = new THREE.Box3();
    for (const target of targets) box.expandByObject(target);
    const normal = new THREE.Vector3(...(lesson.section.normal ?? [1, 0, 0])).normalize();
    const plane = sectionPlane(normal.toArray(), -normal.dot(box.getCenter(new THREE.Vector3())));
    current.section = new Cutaway(stage.renderer, { plane, targets, capColor: theme.three.capColor ?? 0x8c8178, hatchColor: theme.three.ink });
    current.section.enable(true);
  }

  function setExplode(on, options) {
    current.content.exploder.set(on, options);
    document.querySelector('[data-tool="explode"]').classList.toggle('active', on);
    saveUrl();
  }

  function showLesson({ lesson: id, step, explode }) {
    const lesson = lessons.find((entry) => entry.id === id) ?? lessons[0];
    const index = lessons.indexOf(lesson);
    if (current.content) {
      current.assembly?.reset();
      current.content.exploder.set(false, { instant: true });
    }
    selection.reset();
    document.title = `${lesson.title} · Learn ${GUIDE.name.toLowerCase()}`;
    element('lesson-number').textContent = `LESSON ${index + 1}`;
    const content = contents.get(lesson.id);
    const steps = lessonSteps(lesson);
    current.lesson = lesson;
    current.content = content;
    applySection(lesson, content);
    current.assembly = new Assembly(steps.map((entry) => {
      const objects = objectsFor(entry.parts);
      if (objects.length === 0 && entry.parts.length) console.warn(`Lesson ${lesson.id}: no scene objects for ${entry.parts.join(', ')}`);
      return objects;
    }), { lift: (content.view?.radius ?? 50) * 0.45 });
    stage.setContent(content);

    document.querySelector('[data-tool="flip"]').classList.remove('active');
    const xrayButton = document.querySelector('[data-tool="xray"]');
    xrayButton.hidden = !content.hasBoard;
    xrayButton.classList.toggle('active', Boolean(lesson.xray));
    if (content.hasBoard) content.setXray(Boolean(lesson.xray));
    document.querySelector('[data-tool="explode"]').hidden = content.exploder.size === 0;
    setExplode(Boolean(explode) && content.exploder.size > 0, { instant: true });

    // Minimap first: the callout layout keeps the cards off it.
    const schematic = schematicSvg(lesson.schematic);
    element('minimap').hidden = !schematic;
    element('minimap-body').innerHTML = schematic;
    callouts.show(lesson, content);
    panel.show(lesson);
    tryPanel.setLesson(lesson);
    for (const card of document.querySelectorAll('.card')) {
      const active = card.dataset.lesson === lesson.id;
      card.classList.toggle('active', active);
      // Scroll only the strip; scrollIntoView would also scroll the page on narrow screens.
      if (active) card.parentElement.scrollTo({ left: card.offsetLeft - card.parentElement.offsetLeft - 40 });
    }
    for (const button of document.querySelectorAll('.nav-item')) button.classList.toggle('active', button.dataset.page === 'home' && index === 0);

    playback.setSteps(steps.map((entry) => entry.seconds));
    playback.seek(Math.min(step, Math.max(0, steps.length - 1)), 0);
    if (steps.length) playback.play();
    current.dirty = true;
    saveUrl();
  }

  /**
   * Switch the theme live: load its fonts, then in one task apply it (CSS, look, stage, floor) and rebuild every
   * scene with the new materials, so no frame shows new lights on old materials. Same lesson, step and explode.
   */
  let switching = false;
  async function switchTheme(id) {
    if (switching || id === theme.id) return;
    switching = true;
    const next = themeFor(id);
    await loadFonts(next);
    setLook(next.three.look, { physicalKinds: next.three.physicalKinds }); // the machine model picks materials on load
    assets.machine = await loadMachineModel();
    const view = { lesson: current.lesson.id, step: playback.index, explode: current.content.exploder.exploded };
    current.section?.enable(false);
    current.section = null;
    theme = applyTheme(next, { root: document.documentElement, stage });
    callouts.setPalette(theme.callouts);
    tryPanel.readColors();
    await buildContents();
    fillStrip();
    showLesson(view);
    updateProgress();
    writeThemeParam(theme.id);
    picker.value = theme.id;
    switching = false;
  }
  picker.addEventListener('change', () => switchTheme(picker.value));

  const route = () => showLesson(readUrlState(URL_SCHEMA));
  window.addEventListener('hashchange', route);
  route();
  updateProgress();

  document.addEventListener('click', (event) => {
    const lessonButton = event.target.closest('[data-lesson]');
    if (lessonButton) {
      element('overlay').hidden = true;
      location.hash = lessonButton.dataset.lesson;
      return;
    }
    const button = event.target.closest('[data-tool]');
    const tool = button?.dataset.tool;
    if (tool === 'rotate-left') stage.rotate(-1);
    if (tool === 'rotate-right') stage.rotate(1);
    if (tool === 'zoom-out') stage.zoomBy(1 / 1.25);
    if (tool === 'zoom-in') stage.zoomBy(1.25);
    if (tool === 'reset') {
      stage.resetView();
      document.querySelector('[data-tool="flip"]').classList.remove('active');
    }
    if (tool === 'flip') button.classList.toggle('active', stage.flip());
    if (tool === 'xray') current.content.setXray?.(button.classList.toggle('active'));
    if (tool === 'explode') setExplode(!current.content.exploder.exploded);
    if (tool === 'labels') callouts.setVisible(!button.classList.toggle('active'));
    const page = event.target.closest('.nav-item')?.dataset.page;
    if (page === 'home') location.hash = lessons[0].id;
    if (page === 'lessons' || page === 'parts' || page === 'reference') {
      const pages = { lessons: () => lessonsPage(lessons, thumbnails), parts: partsPage, reference: referencePage };
      element('overlay-body').innerHTML = pages[page]();
      element('overlay').hidden = false;
    }
  });
  element('overlay-close').addEventListener('click', () => { element('overlay').hidden = true; });
  element('overlay').addEventListener('click', (event) => { if (event.target === element('overlay')) element('overlay').hidden = true; });
  element('strip-prev').addEventListener('click', () => element('strip-cards').scrollBy({ left: -480 }));
  element('strip-next').addEventListener('click', () => element('strip-cards').scrollBy({ left: 480 }));
  element('minimap-toggle').addEventListener('click', () => {
    element('minimap').classList.toggle('large');
    callouts.layout();
  });

  bindKeys({
    e: () => { if (current.content.exploder.size) setExplode(!current.content.exploder.exploded); },
    ' ': () => playback.toggle(),
    arrowleft: () => playback.back(),
    arrowright: () => playback.next(),
    home: () => playback.restart(),
    escape: () => {
      if (!element('overlay').hidden) element('overlay').hidden = true;
      else if (!panel.closeCard()) selection.select(null);
    },
  });

  new ResizeObserver(() => callouts.layout()).observe(viewport);
  stage.onFrame((seconds) => {
    simulation.step(seconds);
    tryPanel.update(seconds);
    playback.update(seconds);
    if (current.dirty) {
      current.assembly.apply(playback.index, playback.progress);
      current.dirty = false;
    }
    callouts.update();
  });
  element('loader').classList.add('done');
  // Handle for browser checks (playwright-cli eval) during `npm run dev`; not in the build.
  if (import.meta.env.DEV) window.__guide = { stage, selection, playback, panel, current, contents, switchTheme, get theme() { return theme; } };
}

start();
