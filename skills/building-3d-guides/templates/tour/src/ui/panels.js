// DOM of the drawing sheet: zone frame, title blocks, floating table panels, bottom bar, drawers.
// Panels only render; main.js owns the state and passes callbacks. Every number comes from the sim or product.js.
import { JOINTS, PRODUCT, SERVOS } from '../data/product.js';
import { KEYMAP, RENDERS, SHEET, SHOWS, SYSTEMS, VIEW_BUTTONS } from '../data/sheet.js';
import { SPEED } from '../state/viewState.js';
import { specRows } from './specRows.js';

const $ = (id) => document.getElementById(id);
const sign = (value, digits = 1) => `${value >= 0 ? '+' : '−'}${Math.abs(value).toFixed(digits)}`;

function panel(key, body, extraClass = '') {
  const [title, code] = SHEET.panels[key];
  return `<section class="panel ${extraClass}" data-panel="${key}">
    <header><h2>${title}</h2><span class="code">${code}</span></header>
    <div class="body">${body}</div>
  </section>`;
}

/** Zone letters / numbers on the frame and the two title blocks. */
export function renderSheet() {
  const { columns, rows } = SHEET.zones;
  const numbers = Array.from({ length: columns }, (_, index) => `<span>${index + 1}</span>`).join('');
  const letters = rows.map((letter) => `<span>${letter}</span>`).join('');
  document.querySelector('.zones-top').innerHTML = numbers;
  document.querySelector('.zones-bottom').innerHTML = numbers;
  document.querySelector('.zones-left').innerHTML = letters;
  document.querySelector('.zones-right').innerHTML = letters;

  $('title-top').innerHTML = `
    <div class="cell grow product"><b>${SHEET.titleTop.replace('//', '<em>//</em>')}</b></div>
    <div class="cell wide-only">${SHEET.drawing}</div>
    <div class="cell view-name" id="view-name">${SHEET.viewNames.iso}</div>
    <div class="cell wide-only">${SHEET.revision}</div>
    <div class="cell wide-only">${SHEET.sheet}</div>
    <label class="cell style-cell" title="Visual style (T)"><span class="label">STYLE</span><select id="theme-picker" aria-label="Visual style"></select></label>
    <button class="cell help-button" id="help-button" aria-label="Help: every control">? HELP</button>`;

  $('title-bottom').innerHTML = `
    <div class="cell stack plan">
      <b>${SHEET.bottomTitle}</b>
      <span id="scale-text">SCALE 1:1 (SCREEN)</span>
    </div>
    <div class="cell scale-bar wide-only" aria-hidden="true"><div class="bar" id="scale-bar"><i></i><i></i></div><span id="scale-bar-label">0 · 50 · 100 MM</span></div>
    <div class="cell group views"><span class="label">VIEW</span>
      ${VIEW_BUTTONS.map((view) => `<button class="seg" data-view="${view.id}" title="${view.name} view (${view.key})">${view.name}</button>`).join('')}
    </div>
    <div class="cell group run"><span class="label">RUN</span>
      <button class="seg icon" id="pause" title="Pause / run (Space)" aria-label="Pause">❚❚</button>
      <input id="speed" type="range" min="${SPEED.min}" max="${SPEED.max}" step="0.25" value="1" aria-label="Run speed" />
      <output id="speed-value">1.00×</output>
    </div>
    <div class="cell product-line wide-only"><b>${SHEET.productLine}</b></div>`;

  $('hint').innerHTML = SHEET.hint.map((item) => `<span>${item}</span>`).join('');
  $('drawer-tabs').innerHTML = [['control', 'CONTROL'], ['data', 'DATA'], ['none', '✕']]
    .map(([id, name]) => `<button data-drawer-tab="${id}">${name}</button>`).join('');
}

export function renderColumns() {
  const systems = SYSTEMS.map((item) => `
    <button class="row toggle" data-toggle="${item.id}" aria-pressed="false">
      <i class="box"></i><span class="name">${item.name}</span><span class="state" data-state="${item.id}"></span><kbd>${item.key.toUpperCase()}</kbd>
    </button>`).join('');
  const shows = SHOWS.map((item) => `<button class="cellbtn${item.wide ? ' wide' : ''}" data-toggle="${item.id}" aria-pressed="false">${item.name} <kbd>${item.key.toUpperCase()}</kbd></button>`).join('');
  const renders = RENDERS.map((item) => `<button class="seg" data-mode="${item.id}" title="${item.name} (${item.key})">${item.name}</button>`).join('');
  const orthos = ['front', 'side', 'top'].map((name) => `
    <figure class="mini"><figcaption>${name.toUpperCase()}</figcaption><canvas data-ortho="${name}"></canvas><span class="mini-dims" data-ortho-dims="${name}"></span></figure>`).join('');

  $('col-left').innerHTML = [
    panel('systems', `${systems}<button class="row action" data-action="home"><i class="glyph">⌂</i><span class="name">HOME POSE</span><span class="state" id="demo-state"></span><kbd>H</kbd></button>`),
    panel('show', `<div class="grid2">${shows}</div><div class="rule-row"><span class="label">RENDER</span><div class="segs" id="render-segs">${renders}</div></div>
      <button class="cellbtn wide low" data-action="low" aria-pressed="false">LOW QUALITY · NO SHADOWS <kbd>F2</kbd></button>`),
    panel('ortho', `<div class="minis">${orthos}</div>`),
  ].join('');

  const rows = specRows();
  const table = rows.map((row) => `<div class="kv" data-spec="${row.key}" title="source: ${row.source}"><span>${row.label}</span><b>${row.value}</b></div>`).join('');
  const joints = JOINTS.map((joint, index) => `
    <div class="joint" data-joint="${index}">
      <div class="jhead"><span class="jkey">${joint.key}</span><span class="jname">${joint.name}</span><b class="angle">0.0°</b></div>
      <div class="meter range" title="Position inside the joint limits ${joint.min}° … ${joint.max}°"><i class="mark"></i><span class="lim">${joint.min}°</span><span class="lim r">${joint.max}°</span></div>
      <div class="meter load" title="Gravity load / ${SERVOS[joint.servo].model} stall torque"><i class="fill"></i><span class="pct">0 %</span></div>
    </div>`).join('');
  $('col-right').innerHTML = [
    panel('spec', `<div class="unit"><div><small>UNIT ID</small><strong>${PRODUCT.code}</strong><span>${PRODUCT.name}</span></div>
      <svg class="unit-mark" viewBox="0 0 40 40" aria-hidden="true"><path d="M6 34h28M10 34l4-10h12l4 10M18 24l2-12 8-6" fill="none" stroke="currentColor" stroke-width="2.4"/><circle cx="28" cy="6" r="3" fill="currentColor"/></svg></div>
      <div class="kvs">${table}</div>`, 'spec'),
    panel('joints', `<div class="legend"><span>ANGLE · LIMIT MARGIN</span><span>LOAD / STALL</span></div>${joints}
      <div class="tcp">
        <div class="kv"><span>TCP X</span><b data-tcp="x">0</b></div><div class="kv"><span>TCP Y</span><b data-tcp="y">0</b></div>
        <div class="kv"><span>TCP Z</span><b data-tcp="z">0</b></div><div class="kv"><span>PITCH</span><b data-tcp="pitch">0</b></div>
        <div class="kv"><span>SPEED</span><b data-tcp="speed">0</b></div><div class="kv"><span>GRIP GAP</span><b data-tcp="grip">0</b></div>
      </div>
      <div class="status" id="arm-note">READY</div>`),
    panel('camera', `<div class="cam"><canvas id="cam-canvas"></canvas><span class="cam-off" id="cam-off">CAMERA OFF</span><span class="cam-tag">OV2640 · 66° · TOOL AXIS</span></div>`, 'camera'),
  ].join('');
}

/** Toggle buttons: pressed state + state text. `on` is a Set of toggle ids. */
export function syncToggles(on, mode, extra = {}) {
  for (const button of document.querySelectorAll('[data-toggle]')) {
    const pressed = on.has(button.dataset.toggle);
    button.classList.toggle('on', pressed);
    button.setAttribute('aria-pressed', String(pressed));
  }
  for (const item of SYSTEMS) {
    const label = document.querySelector(`[data-state="${item.id}"]`);
    if (label) label.textContent = item.states[on.has(item.id) ? 1 : 0];
  }
  for (const button of document.querySelectorAll('[data-mode]')) button.classList.toggle('on', button.dataset.mode === mode);
  const low = document.querySelector('[data-action="low"]');
  if (low) {
    low.classList.toggle('on', Boolean(extra.low));
    low.setAttribute('aria-pressed', String(Boolean(extra.low)));
  }
}

export function syncView(view) {
  for (const button of document.querySelectorAll('[data-view]')) button.classList.toggle('on', button.dataset.view === view);
  $('view-name').textContent = SHEET.viewNames[view];
}

/** JOINTS // KINEMATICS panel from sim telemetry. */
export function renderTelemetry(telemetry, note, reachable, demoLabel) {
  telemetry.q.forEach((angle, index) => {
    const joint = JOINTS[index];
    const row = document.querySelector(`[data-joint="${index}"]`);
    row.querySelector('.angle').textContent = `${sign(angle)}°`;
    const position = (angle - joint.min) / (joint.max - joint.min);
    row.querySelector('.mark').style.left = `${(position * 100).toFixed(1)}%`;
    const margin = telemetry.margins[index];
    row.querySelector('.range').classList.toggle('warn', margin < 10);
    const load = telemetry.load[index];
    const fill = row.querySelector('.fill');
    fill.style.width = `${Math.min(100, load).toFixed(1)}%`;
    row.querySelector('.load').classList.toggle('warn', load > 60);
    row.querySelector('.pct').textContent = index === 0 ? 'NO GRAVITY LOAD' : `${load.toFixed(0)} %`;
  });
  const { tcp } = telemetry;
  const set = (key, text) => { document.querySelector(`[data-tcp="${key}"]`).textContent = text; };
  set('x', `${tcp.x.toFixed(1)} MM`);
  set('y', `${tcp.y.toFixed(1)} MM`);
  set('z', `${tcp.z.toFixed(1)} MM`);
  set('pitch', `${sign(tcp.pitch, 0)}°`);
  set('speed', `${telemetry.speed.toFixed(0)} MM/S`);
  set('grip', `${telemetry.gripperWidth.toFixed(1)} MM${telemetry.payload ? ` · ${telemetry.payload} G` : ''}`);
  const status = $('arm-note');
  status.textContent = note;
  status.classList.toggle('bad', !reachable || /POWER OFF|STOPPED/.test(note));
  $('demo-state').textContent = demoLabel ?? '';
}

export function renderHelp() {
  $('help').innerHTML = `<div class="help-sheet panel">
    <header><h2 id="help-title">EVERY CONTROL</h2><span class="code">H-00</span></header>
    <div class="body keys">${KEYMAP.map(([key, text]) => `<div class="kv"><kbd>${key}</kbd><span>${text}</span></div>`).join('')}</div>
    <p class="help-foot">DRAG · ORBIT &nbsp; RIGHT-DRAG · PAN &nbsp; WHEEL · ZOOM &nbsp; CLICK PART · SELECT &nbsp; CLICK MAT · SEND TCP &nbsp; DRAG ◎ · MOVE TARGET (SHIFT · HEIGHT). THE ADDRESS BAR KEEPS THE VIEW: COPY IT TO SHARE.</p>
    <button class="cellbtn wide" id="help-close">CLOSE <kbd>ESC</kbd></button>
  </div>`;
}
