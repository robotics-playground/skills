import { icon } from '@core/icons.js';
import { fittedIn, lessonSteps, partInfo } from '../data/parts.js';
import { escape, money, partTable, pinTable, specTable } from './tables.js';

/** Turn **word** into a highlighted key word. */
const emphasize = (text) => text.replace(/\*\*(.+?)\*\*/g, '<strong class="key">$1</strong>');

const TABS = [
  ['overview', 'OVERVIEW', 'book'],
  ['parts', 'PARTS', 'list'],
  ['steps', 'STEPS', 'steps'],
  ['try', 'TRY IT', 'sliders'],
];

/** BOM refs listed for a lesson, one per entry ("R1,R2" in the BOM stays split). */
const refsOf = (lesson) => lesson.parts.flatMap((entry) => entry.split(',').map((ref) => ref.trim()));

/**
 * Right-hand lesson panel: tabs Overview · Parts · Steps · Try it, and the part card that replaces them.
 * hooks: { progress (core ProgressStore), lessons, onHover(keys | null), onStep(index), onGoto(lessonId, stepIndex),
 *          onProgress(), onCardClosed() }.
 */
export class LessonPanel {
  constructor(tabBar, body, tryElement, hooks) {
    this.tabBar = tabBar;
    this.body = body;
    this.tryElement = tryElement;
    this.hooks = hooks;
    this.tab = 'overview';
    this.card = null;
    this.step = { index: 0, progress: 0 };
    this.tabBar.innerHTML = TABS.map(([id, label, iconName]) => `<button class="tab" role="tab" data-tab="${id}">${icon(iconName, 15)}<span>${label}</span></button>`).join('');
    this.tabBar.addEventListener('click', (event) => {
      const button = event.target.closest('[data-tab]');
      if (!button) return;
      this.card = null;
      this.tab = button.dataset.tab;
      this.render();
    });
    this.body.addEventListener('click', (event) => this.onClick(event));
    this.body.addEventListener('pointerover', (event) => {
      const row = event.target.closest('[data-keys]');
      if (row && row.dataset.keys) this.hooks.onHover(row.dataset.keys.split(','));
    });
    this.body.addEventListener('pointerout', (event) => {
      const row = event.target.closest('[data-keys]');
      if (row && !row.contains(event.relatedTarget)) this.hooks.onHover(null);
    });
  }

  get steps() { return lessonSteps(this.lesson); }
  get checklist() { return this.hooks.progress.checklist(`steps:${this.lesson.id}`); }

  show(lesson, { tab } = {}) {
    this.lesson = lesson;
    this.card = null;
    this.tab = tab ?? 'overview';
    this.step = { index: 0, progress: 0 };
    this.render();
  }

  onClick(event) {
    const target = event.target;
    if (target.closest('.done-button')) {
      this.hooks.progress.toggle(this.lesson.id);
      this.hooks.onProgress();
      this.render();
      return;
    }
    const tick = target.closest('[data-tick]');
    if (tick) {
      this.checklist.toggle(Number(tick.dataset.tick));
      this.afterTick();
      return;
    }
    const stepRow = target.closest('[data-step]');
    if (stepRow) {
      this.hooks.onStep(Number(stepRow.dataset.step));
      return;
    }
    const partRow = target.closest('[data-part]');
    if (partRow) {
      this.showPart(partRow.dataset.part);
      return;
    }
    const go = target.closest('[data-goto]');
    if (go) {
      this.hooks.onGoto(go.dataset.goto, Number(go.dataset.gotoStep));
      return;
    }
    if (target.closest('.card-back')) this.closeCard();
  }

  /** Tick a step (playback finished it). Marks the lesson done when every step is ticked. */
  tickStep(index) {
    if (this.checklist.has(index)) return;
    this.checklist.set(index, true);
    this.afterTick();
  }

  afterTick() {
    const total = this.steps.length;
    if (total && this.checklist.count() >= total && !this.hooks.progress.has(this.lesson.id)) this.hooks.progress.set(this.lesson.id, true);
    this.hooks.onProgress();
    this.renderStepState();
  }

  /** Current playback step: highlights the row without re-rendering the tab. */
  setStep(index, progress) {
    this.step = { index, progress };
    this.renderStepState();
  }

  renderStepState() {
    for (const row of this.body.querySelectorAll('.step-row')) {
      const index = Number(row.dataset.step);
      row.classList.toggle('current', index === this.step.index);
      row.classList.toggle('ticked', this.checklist.has(index));
      const bar = row.querySelector('.step-progress b');
      if (bar) bar.style.width = `${index < this.step.index ? 100 : index === this.step.index ? Math.round(this.step.progress * 100) : 0}%`;
      const tick = row.querySelector('[data-tick]');
      if (tick) tick.innerHTML = this.checklist.has(index) ? icon('check', 12) : '';
    }
    const counter = this.body.querySelector('.step-count');
    if (counter) counter.textContent = `${this.checklist.count()} / ${this.steps.length} done`;
  }

  /** Part card for a BOM ref (or a plain label when the object has no BOM entry). */
  showPart(ref, label) {
    this.card = { ref, label };
    this.render();
  }

  closeCard() {
    if (!this.card) return false;
    this.card = null;
    this.render();
    this.hooks.onCardClosed?.();
    return true;
  }

  render() {
    for (const button of this.tabBar.children) button.classList.toggle('active', !this.card && button.dataset.tab === this.tab);
    const tryTab = this.tab === 'try' && !this.card;
    this.body.hidden = tryTab;
    this.tryElement.hidden = !tryTab;
    if (tryTab) return;
    this.body.scrollTop = 0;
    if (this.card) this.body.innerHTML = this.cardHtml();
    else if (this.tab === 'parts') this.body.innerHTML = this.partsHtml();
    else if (this.tab === 'steps') this.body.innerHTML = this.stepsHtml();
    else this.body.innerHTML = this.overviewHtml();
    this.renderStepState();
  }

  overviewHtml() {
    const { lesson } = this;
    const done = this.hooks.progress.has(lesson.id);
    const warning = lesson.warning ? `<p class="warning"><b>${lesson.warning.split('.')[0]}.</b>${lesson.warning.slice(lesson.warning.indexOf('.') + 1)}</p>` : '';
    const points = lesson.points.length
      ? `<ul class="points">${lesson.points.map((point) => `<li><span class="icon-box">${icon(point.icon, 18)}</span><span>${emphasize(point.text)}</span></li>`).join('')}</ul>`
      : '';
    const terms = lesson.terms?.length
      ? `<div class="terms"><h3>Key words</h3><dl>${lesson.terms.map(([term, meaning]) => `<dt>${term}</dt><dd>${meaning}</dd>`).join('')}</dl></div>`
      : '';
    const specs = lesson.specs?.length ? `<h3>Specs</h3>${specTable(lesson.specs)}` : '';
    return `<h2>${lesson.heading}</h2>${warning}<p class="intro">${emphasize(lesson.intro)}</p>${points}${terms}${specs}
      <button class="done-button ${done ? 'done' : ''}">${done ? '✓ Lesson done' : 'Mark lesson done'}</button>`;
  }

  partsHtml() {
    const rows = refsOf(this.lesson).map((ref) => {
      const info = partInfo(ref);
      return `<li class="part-row" data-keys="${ref}" data-part="${ref}"><span class="chip">${ref}</span>
        <span><b>${escape(info?.name ?? ref)}</b><small>${escape(info?.role ?? '')}</small></span>${icon('chevronRight', 14)}</li>`;
    }).join('');
    return `<h2>Parts in this lesson</h2><p class="hint-line">Hover a row to see the part alone. Click for its card.</p>
      <ul class="part-rows">${rows}</ul>
      <h3>Pinout</h3>${pinTable(this.lesson.pins.signals)}
      <h3>Bill of materials</h3>${partTable(refsOf(this.lesson))}`;
  }

  stepsHtml() {
    const steps = this.steps;
    if (!steps.length) return '<h2>Steps</h2><p>This lesson has no steps.</p>';
    const rows = steps.map((step, index) => `
      <li class="step-row" data-step="${index}" data-keys="${step.parts.join(',')}">
        <button class="tick" data-tick="${index}" aria-label="Tick step ${index + 1}"></button>
        <span class="step-number">${String(index + 1).padStart(2, '0')}</span>
        <span class="step-text">${emphasize(step.text)}<span class="step-progress"><b></b></span></span>
      </li>`).join('');
    const warning = this.lesson.warning ? `<p class="warning"><b>${this.lesson.warning}</b></p>` : '';
    return `<div class="steps-head"><h2>Steps</h2><span class="step-count"></span></div>${warning}
      <p class="hint-line">Playback builds the scene step by step. Click a step to jump to it.</p><ol class="step-rows">${rows}</ol>`;
  }

  cardHtml() {
    const { ref, label } = this.card;
    const info = ref ? partInfo(ref) : null;
    const back = `<button class="card-back">${icon('arrowLeft', 14)} Back to ${this.tab}</button>`;
    if (!info) return `${back}<div class="part-card"><h2>${escape(label ?? ref ?? 'Part')}</h2><p>No BOM line for this object.</p></div>`;
    const fitted = fittedIn(ref, this.hooks.lessons);
    const lesson = fitted ? this.hooks.lessons[fitted.lessonIndex] : null;
    const goto = lesson
      ? `<div class="fitted"><span>Fitted in lesson ${fitted.lessonIndex + 1} · ${escape(lesson.title)}, step ${fitted.stepIndex + 1}</span>
          <button data-goto="${lesson.id}" data-goto-step="${fitted.stepIndex}">Go ${icon('arrowRight', 14)}</button></div>`
      : '';
    const facts = [...info.specs];
    if (info.qty) facts.push(['Quantity', info.qty, 'BOM']);
    if (info.cost) facts.push(['Unit cost', money(info.cost), 'BOM']);
    return `${back}<div class="part-card">
      <span class="chip">${escape(ref)}</span>
      <h2>${escape(info.name)}</h2>
      <p class="intro">${escape(info.role)}</p>
      ${info.note && info.note !== info.role ? `<p class="source">${escape(info.note)}</p>` : ''}
      <h3>Specs</h3>${specTable(facts)}
      ${goto}</div>`;
  }
}
