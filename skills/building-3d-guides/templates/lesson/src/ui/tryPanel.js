import { icon } from '@core/icons.js';

const GRAPH_SECONDS = 60;
const SAMPLE_SECONDS = 0.25;
const LOG_SECONDS = 2;
const LOG_LIMIT = 120;

const escape = (text) => text.replace(/&/g, '&amp;').replace(/</g, '&lt;');

/** Light highlight for config text: comments (`#`, `//`), INI sections, `key: value` and `key = value`. */
function highlight(code) {
  return code.split('\n').map((line) => {
    const escaped = escape(line);
    const commentAt = [escaped.indexOf('//'), escaped.indexOf('#')].filter((index) => index >= 0).sort((a, b) => a - b)[0] ?? -1;
    const content = commentAt >= 0 ? escaped.slice(0, commentAt) : escaped;
    const comment = commentAt >= 0 ? `<span class="tok-comment">${escaped.slice(commentAt)}</span>` : '';
    let body = content;
    const separator = content.search(/[:=]/);
    if (/^\s*\[.*\]\s*$/.test(content)) body = `<span class="tok-section">${content}</span>`;
    else if (separator > 0) body = `<span class="tok-key">${content.slice(0, separator)}</span>${content[separator]}<span class="tok-value">${content.slice(separator + 1)}</span>`;
    return `<span class="line">${body}${comment}</span>`;
  }).join('');
}

/**
 * "Try it yourself": lesson config, Run button, simulation controls, graph and console.
 * Generic: everything project-specific comes from the Simulation (controls, toggles, readouts, graph, logLine).
 */
export class TryPanel {
  constructor(element, simulation) {
    this.element = element;
    this.simulation = simulation;
    this.view = 'config';
    this.samples = [];
    this.sampleClock = 0;
    this.logClock = 0;
    this.elapsed = 0;
    this.log = [];
    simulation.onEvent((text, kind) => this.write(text, kind));
    this.write(`Firmware not started. Press Run.`, 'warn');
    element.addEventListener('click', (event) => this.onClick(event));
    element.addEventListener('input', (event) => {
      const control = simulation.controls.find((entry) => entry.id === event.target.id);
      if (!control) return;
      control.set(Number(event.target.value));
      this.renderControls();
    });
  }

  setLesson(lesson) {
    this.lesson = lesson;
    this.render();
  }

  write(text, kind = 'info') {
    this.log.push({ text: `${this.elapsed.toFixed(0).padStart(3)}s  ${text}`, kind });
    if (this.log.length > LOG_LIMIT) this.log.shift();
    const consoleElement = this.element.querySelector('.console');
    if (consoleElement) this.renderConsole(consoleElement);
  }

  active() {
    const { state } = this.simulation;
    return state.running && state.mcuPowered !== false;
  }

  onClick(event) {
    const button = event.target.closest('button');
    if (!button) return;
    const { simulation } = this;
    if (button.dataset.action === 'run') {
      if (simulation.state.running) simulation.stop(); else simulation.start();
      this.view = 'monitor';
      this.render();
    } else if (button.dataset.action === 'view') {
      this.view = button.dataset.view;
      this.render();
    } else if (button.dataset.action === 'copy') {
      navigator.clipboard?.writeText(this.lesson.config).then(() => this.write('Config copied.'), () => this.write('Copy is blocked in this browser.', 'warn'));
    } else if (button.dataset.toggle) {
      const toggle = simulation.toggles.find((entry) => entry.id === button.dataset.toggle);
      toggle.set(!toggle.get());
      this.renderControls();
    }
  }

  render() {
    const { running } = this.simulation.state;
    const [startLabel, stopLabel] = this.simulation.runLabels;
    const runLabel = running ? stopLabel : startLabel;
    this.element.innerHTML = `
      <div class="try-head">
        <h2>TRY IT YOURSELF</h2>
        <div class="try-tabs">
          <button data-action="view" data-view="config" class="${this.view === 'config' ? 'active' : ''}">CONFIG</button>
          <button data-action="view" data-view="monitor" class="${this.view === 'monitor' ? 'active' : ''}">MONITOR</button>
        </div>
        <button class="icon-button" data-action="copy" title="Copy config">${icon('copy', 16)}</button>
        <button class="run-button ${running ? 'running' : ''}" data-action="run" title="${runLabel}" aria-label="${runLabel}">${icon(running ? 'stop' : 'play', 16)}</button>
      </div>
      <div class="try-body">${this.view === 'config' ? `<pre class="code">${highlight(this.lesson.config)}</pre>` : this.monitorHtml()}</div>`;
    if (this.view === 'monitor') {
      this.renderControls();
      this.renderConsole(this.element.querySelector('.console'));
    }
  }

  monitorHtml() {
    const { controls, readouts } = this.simulation;
    const keys = [...new Set(['status', ...this.lesson.readouts])].filter((key) => readouts[key]);
    return `<div class="monitor">
      <div class="controls">${controls.map((control) => `
        <label for="${control.id}">${control.label} <b data-value="${control.id}"></b></label>
        <input id="${control.id}" type="range" min="${control.min}" max="${control.max}" step="${control.step}" style="grid-column: 1 / -1" />`).join('')}
      </div>
      <div class="toggles" id="toggles"></div>
      <div class="readouts">${keys.map((key) => `<div class="readout"><span>${readouts[key][0]}</span><b data-readout="${key}"></b></div>`).join('')}</div>
      <canvas class="graph" width="760" height="172"></canvas>
      <pre class="console"></pre>
      <span class="estimate">Simulation for illustration. Values marked estimate in the docs are not measured.</span>
    </div>`;
  }

  renderControls() {
    for (const control of this.simulation.controls) {
      const slider = this.element.querySelector(`#${control.id}`);
      if (!slider) return;
      if (document.activeElement !== slider) slider.value = control.get();
      this.element.querySelector(`[data-value="${control.id}"]`).textContent = control.format(control.get());
    }
    this.element.querySelector('#toggles').innerHTML = this.simulation.toggles
      .map((toggle) => `<button class="toggle ${toggle.fault ? 'fault' : ''} ${toggle.get() ? 'on' : ''}" data-toggle="${toggle.id}">${toggle.label}</button>`).join('');
    const run = this.element.querySelector('.run-button');
    const { running } = this.simulation.state;
    run.classList.toggle('running', running);
    run.innerHTML = icon(running ? 'stop' : 'play', 16);
  }

  renderConsole(element) {
    element.innerHTML = this.log.map((entry) => `<span class="${entry.kind}">${escape(entry.text)}</span>`).join('\n');
    element.scrollTop = element.scrollHeight;
  }

  /** Per-frame update: readouts, graph samples and periodic console lines. */
  update(seconds) {
    const { state, graph, readouts } = this.simulation;
    this.elapsed += seconds;
    this.sampleClock += seconds;
    if (this.sampleClock >= SAMPLE_SECONDS) {
      this.sampleClock = 0;
      this.samples.push({ line: graph.line(state), bar: graph.bar(state) });
      if (this.samples.length > GRAPH_SECONDS / SAMPLE_SECONDS) this.samples.shift();
    }
    this.logClock += seconds;
    if (this.active() && this.logClock >= LOG_SECONDS) {
      this.logClock = 0;
      this.write(this.simulation.logLine(state));
    }
    if (this.view !== 'monitor') return;
    for (const element of this.element.querySelectorAll('[data-readout]')) element.textContent = readouts[element.dataset.readout][1](state);
    this.drawGraph();
  }

  /** Graph colours from the page theme (CSS variables). Call again after a theme switch. */
  readColors() {
    const style = getComputedStyle(this.element);
    const read = (name, fallback) => style.getPropertyValue(name).trim() || fallback;
    this.colors = { ink: read('--ink', '#1d2a44'), muted: read('--muted', '#6b6f7b'), accent: read('--accent', '#f2711c'), font: read('--font-head', 'sans-serif') };
    return this.colors;
  }

  drawGraph() {
    const canvas = this.element.querySelector('canvas.graph');
    if (!canvas) return;
    const { minimum, maximum, unit, levels, barLabel } = this.simulation.graph;
    const context = canvas.getContext('2d');
    const { width, height } = canvas;
    const y = (value) => height - ((value - minimum) / (maximum - minimum)) * height;
    const step = width / (GRAPH_SECONDS / SAMPLE_SECONDS);
    const colors = this.colors ?? this.readColors();
    context.clearRect(0, 0, width, height);
    context.fillStyle = colors.ink;
    context.globalAlpha = 0.12;
    this.samples.forEach((sample, index) => {
      const barHeight = sample.bar * height * 0.35;
      context.fillRect(index * step, height - barHeight, step + 0.5, barHeight);
    });
    context.globalAlpha = 1;
    context.setLineDash([6, 6]);
    context.strokeStyle = colors.muted;
    context.lineWidth = 1.5;
    for (const level of levels) {
      context.beginPath();
      context.moveTo(0, y(level));
      context.lineTo(width, y(level));
      context.stroke();
    }
    context.setLineDash([]);
    context.strokeStyle = colors.accent;
    context.lineWidth = 3;
    context.beginPath();
    this.samples.forEach((sample, index) => {
      if (index === 0) context.moveTo(0, y(sample.line)); else context.lineTo(index * step, y(sample.line));
    });
    context.stroke();
    context.fillStyle = colors.muted;
    context.font = `20px ${colors.font}`;
    context.fillText(`${maximum} ${unit}`, 8, 22);
    context.fillText(barLabel, width - 70, height - 8);
  }
}
