import { icon } from './icons.js';
import { partTable, pinTable, specTable } from './tables.js';

/** Turn **word** into a highlighted key word. */
const emphasize = (text) => text.replace(/\*\*(.+?)\*\*/g, '<strong class="key">$1</strong>');

const TABS = [
  ['overview', 'OVERVIEW'],
  ['pinout', 'PINOUT'],
  ['parts', 'PARTS'],
  ['specs', 'SPECS'],
];

/** Right-hand lesson panel with four tabs. */
export class LessonPanel {
  constructor(tabBar, body, progress, onProgress) {
    this.tabBar = tabBar;
    this.body = body;
    this.progress = progress;
    this.onProgress = onProgress;
    this.tab = 'overview';
    this.tabBar.innerHTML = TABS.map(([id, label]) => `<button class="tab" role="tab" data-tab="${id}">${label}</button>`).join('');
    this.tabBar.addEventListener('click', (event) => {
      const button = event.target.closest('[data-tab]');
      if (!button) return;
      this.tab = button.dataset.tab;
      this.render();
    });
    this.body.addEventListener('click', (event) => {
      if (!event.target.closest('.done-button')) return;
      this.progress.toggle(this.lesson.id);
      this.onProgress();
      this.render();
    });
  }

  show(lesson) {
    this.lesson = lesson;
    this.tab = 'overview';
    this.render();
  }

  render() {
    const { lesson } = this;
    for (const button of this.tabBar.children) button.classList.toggle('active', button.dataset.tab === this.tab);
    this.body.scrollTop = 0;
    if (this.tab === 'pinout') this.body.innerHTML = pinTable(lesson.pins.signals);
    if (this.tab === 'parts') this.body.innerHTML = partTable(lesson.parts);
    if (this.tab === 'specs') this.body.innerHTML = specTable(lesson.specs);
    if (this.tab === 'overview') this.body.innerHTML = this.overview();
  }

  overview() {
    const { lesson } = this;
    const done = this.progress.has(lesson.id);
    const warning = lesson.warning ? `<p class="warning"><b>${lesson.warning.split('.')[0]}.</b>${lesson.warning.slice(lesson.warning.indexOf('.') + 1)}</p>` : '';
    const steps = lesson.steps ? `<h3>Steps</h3><ol class="steps">${lesson.steps.map((step) => `<li>${emphasize(step)}</li>`).join('')}</ol>` : '';
    const points = lesson.points.length
      ? `<ul class="points">${lesson.points.map((point) => `<li><span class="icon-box">${icon(point.icon, 18)}</span><span>${emphasize(point.text)}</span></li>`).join('')}</ul>`
      : '';
    const terms = lesson.terms?.length
      ? `<div class="terms"><h3>Key words</h3><dl>${lesson.terms.map(([term, meaning]) => `<dt>${term}</dt><dd>${meaning}</dd>`).join('')}</dl></div>`
      : '';
    return `<h2>${lesson.heading}</h2>${warning}<p class="intro">${emphasize(lesson.intro)}</p>${points}${steps}${terms}
      <button class="done-button ${done ? 'done' : ''}">${done ? '✓ Lesson done' : 'Mark lesson done'}</button>`;
  }
}
