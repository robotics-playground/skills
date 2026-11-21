import '@fontsource/barlow/400.css';
import '@fontsource/barlow/600.css';
import '@fontsource/barlow-semi-condensed/500.css';
import '@fontsource/barlow-semi-condensed/600.css';
import '@fontsource/barlow-semi-condensed/700.css';
import '@fontsource/jetbrains-mono/400.css';
import '@fontsource/jetbrains-mono/700.css';
import './style.css';

import { GUIDE } from './data/guide.js';
import { lessons } from './data/lessons.js';
import { Simulation } from './sim/simulation.js';
import { loadMachineModel } from './three/machineModel.js';
import { buildScene } from './three/scenes.js';
import { Stage } from './three/stage.js';
import { Callouts } from './ui/callouts.js';
import { icon } from './ui/icons.js';
import { lessonsPage, partsPage, referencePage } from './ui/pages.js';
import { LessonPanel } from './ui/panel.js';
import { Progress } from './ui/progress.js';
import { schematicSvg } from './ui/schematics.js';
import { TryPanel } from './ui/tryPanel.js';

const element = (id) => document.getElementById(id);
const THUMBNAIL_SIZE = [240, 150];
const NAV = { home: ['home', 'Home'], lessons: ['book', 'Lessons'], parts: ['list', 'Parts'], reference: ['info', 'Reference'] };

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
    ['rotateLeft', 'Rotate left (Q)', 'rotate-left'], ['rotateRight', 'Rotate right (E)', 'rotate-right'], 'sep',
    ['minus', 'Zoom out', 'zoom-out'], ['plus', 'Zoom in', 'zoom-in'], 'sep',
    ['reset', 'Reset view', 'reset'], ['labels', 'Show or hide labels', 'labels'], ['xray', 'X-ray: see the wires under the board', 'xray'], ['flip', 'Flip: view from below / above (or right-drag under the board)', 'flip'],
  ].map((entry) => (entry === 'sep' ? '<span class="sep"></span>' : `<button data-tool="${entry[2]}" title="${entry[1]}" aria-label="${entry[1]}">${icon(entry[0], 18)}</button>`)).join('');
}

const nextFrame = () => new Promise((resolve) => requestAnimationFrame(resolve));

async function start() {
  fillStaticTexts();
  await Promise.all([
    document.fonts.load('600 16px "Barlow Semi Condensed"'),
    document.fonts.load('700 16px "Barlow Semi Condensed"'),
    document.fonts.load('700 16px "JetBrains Mono"'),
  ]);

  const simulation = new Simulation();
  const progress = new Progress();
  const viewport = element('viewport');
  const stage = new Stage(element('stage'));
  const callouts = new Callouts(viewport, element('callouts'), element('leaders'), stage);
  const tryPanel = new TryPanel(element('try'), simulation);

  const assets = { machine: await loadMachineModel() };
  const contents = new Map();
  const thumbnails = new Map();
  for (const [index, lesson] of lessons.entries()) {
    const content = buildScene(lesson.id, simulation, assets);
    contents.set(lesson.id, content);
    thumbnails.set(lesson.id, stage.thumbnail(content, ...THUMBNAIL_SIZE));
    element('loader-fill').style.width = `${((index + 1) / lessons.length) * 100}%`;
    element('loader-text').textContent = `DRAWING THE LESSONS · ${index + 1} / ${lessons.length}`;
    await nextFrame();
  }

  const updateProgress = () => {
    const count = lessons.filter((lesson) => progress.has(lesson.id)).length;
    element('progress-count').textContent = `${count}/${lessons.length}`;
    element('bar-fill').style.width = `${(count / lessons.length) * 100}%`;
    for (const check of document.querySelectorAll('.card .check')) {
      const done = progress.has(check.dataset.lesson);
      check.classList.toggle('done', done);
      check.innerHTML = done ? icon('check', 11) : '';
    }
  };
  const panel = new LessonPanel(element('tabs'), element('panel-body'), progress, updateProgress);

  element('strip-cards').innerHTML = lessons.map((lesson, index) => `
    <button class="card" data-lesson="${lesson.id}"><img src="${thumbnails.get(lesson.id)}" alt="" />
    <span>${index + 1}. ${lesson.title}</span><i class="check" data-lesson="${lesson.id}"></i></button>`).join('');

  function showLesson(id) {
    const lesson = lessons.find((entry) => entry.id === id) ?? lessons[0];
    const index = lessons.indexOf(lesson);
    document.title = `${lesson.title} · Learn ${GUIDE.name.toLowerCase()}`;
    element('lesson-number').textContent = `LESSON ${index + 1}`;
    const content = contents.get(lesson.id);
    stage.setContent(content);
    document.querySelector('[data-tool="flip"]').classList.remove('active');
    const xrayButton = document.querySelector('[data-tool="xray"]');
    xrayButton.hidden = !content.hasBoard;
    xrayButton.classList.toggle('active', Boolean(lesson.xray));
    if (content.hasBoard) content.setXray(Boolean(lesson.xray));
    callouts.show(lesson, contents.get(lesson.id));
    panel.show(lesson);
    tryPanel.setLesson(lesson);
    const schematic = schematicSvg(lesson.schematic);
    element('minimap').hidden = !schematic;
    element('minimap-body').innerHTML = schematic;
    for (const card of document.querySelectorAll('.card')) {
      const active = card.dataset.lesson === lesson.id;
      card.classList.toggle('active', active);
      // Scroll only the strip; scrollIntoView would also scroll the page on narrow screens.
      if (active) card.parentElement.scrollTo({ left: card.offsetLeft - card.parentElement.offsetLeft - 40 });
    }
    for (const button of document.querySelectorAll('.nav-item')) button.classList.toggle('active', button.dataset.page === 'home' && index === 0);
  }

  const route = () => showLesson(location.hash.slice(1));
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
    const tool = event.target.closest('[data-tool]')?.dataset.tool;
    if (tool === 'rotate-left') stage.rotate(-1);
    if (tool === 'rotate-right') stage.rotate(1);
    if (tool === 'zoom-out') stage.zoomBy(1 / 1.25);
    if (tool === 'zoom-in') stage.zoomBy(1.25);
    if (tool === 'reset') {
      stage.resetView();
      document.querySelector('[data-tool="flip"]').classList.remove('active');
    }
    if (tool === 'flip') document.querySelector('[data-tool="flip"]').classList.toggle('active', stage.flip());
    if (tool === 'xray') {
      const button = event.target.closest('[data-tool]');
      contents.get(location.hash.slice(1) || lessons[0].id)?.setXray(button.classList.toggle('active'));
    }
    if (tool === 'labels') {
      const button = event.target.closest('[data-tool]');
      const hidden = button.classList.toggle('active');
      callouts.setVisible(!hidden);
    }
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
  element('minimap-toggle').addEventListener('click', () => element('minimap').classList.toggle('large'));

  const tooltip = element('tooltip');
  stage.renderer.domElement.addEventListener('pointermove', (event) => {
    const hit = stage.pick(event);
    tooltip.hidden = !hit;
    if (!hit) return;
    const bounds = viewport.getBoundingClientRect();
    tooltip.textContent = hit.userData.label;
    tooltip.style.left = `${event.clientX - bounds.left}px`;
    tooltip.style.top = `${event.clientY - bounds.top}px`;
  });
  stage.renderer.domElement.addEventListener('pointerleave', () => { tooltip.hidden = true; });

  new ResizeObserver(() => callouts.layout()).observe(viewport);
  stage.onFrame((seconds) => {
    simulation.step(seconds);
    tryPanel.update(seconds);
    callouts.update();
  });
  element('loader').classList.add('done');
}

start();
