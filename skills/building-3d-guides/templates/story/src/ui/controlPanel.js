import { motorRpm, potVoltage } from '../sim/servo.js';

// Stop 7: pulse-width slider, readouts, the pulse drawn on a 0–3 ms scale, and a live chart of the error
// (target − measured angle) over the last 4 s. Reads the ServoSim; the slider writes its pulse.

const SVG_NS = 'http://www.w3.org/2000/svg';

export function createControlPanel(element, sim) {
  const { minUs, maxUs, centreUs, frameMs } = sim.params;
  element.innerHTML = `
    <label class="slider-row" for="pulse">
      <span>Pulse width</span><output id="pulse-out">${centreUs} µs</output>
    </label>
    <input id="pulse" type="range" min="${minUs}" max="${maxUs}" step="10" value="${centreUs}" aria-describedby="pulse-help" />
    <div class="slider-scale" id="pulse-help"><span>${minUs} µs · −${sim.params.travel}°</span><span>${centreUs}</span><span>${maxUs} µs · +${sim.params.travel}°</span></div>
    <svg class="pulse" viewBox="0 0 300 62" role="img" aria-label="Pulse waveform"></svg>
    <dl class="readouts">
      <div><dt>Target</dt><dd id="r-target">0.0°</dd></div>
      <div><dt>Measured</dt><dd id="r-angle">0.0°</dd></div>
      <div><dt>Error</dt><dd id="r-error">0.0°</dd></div>
      <div><dt>Motor</dt><dd id="r-duty">0 %</dd></div>
      <div><dt>Motor speed</dt><dd id="r-rpm">0 rpm</dd></div>
      <div><dt>Pot wiper</dt><dd id="r-pot">2.40 V</dd></div>
    </dl>
    <figure class="chart">
      <figcaption>Error, target − measured (°), last 4 s</figcaption>
      <canvas id="error-chart" width="600" height="150" role="img" aria-label="Live chart of the angle error over the last four seconds"></canvas>
    </figure>`;
  const $ = (id) => element.querySelector(`#${id}`);
  const slider = $('pulse');
  const out = $('pulse-out');
  const svg = element.querySelector('.pulse');
  const canvas = $('error-chart');
  const context = canvas.getContext('2d');
  const panel = { touched: false };

  // Pulse drawing: 0–3 ms of the 20 ms frame, ticks at 1 / 1.5 / 2 ms.
  const x = (ms) => 12 + (ms / 3) * 276;
  svg.innerHTML = `<line class="axis" x1="12" y1="44" x2="288" y2="44"/>${[1, 1.5, 2].map((ms) => `<line class="tick" x1="${x(ms)}" y1="40" x2="${x(ms)}" y2="48"/><text x="${x(ms)}" y="58">${ms} ms</text>`).join('')}`
    + `<polyline class="wave" points=""/><text class="frame-note" x="288" y="10">of a ${frameMs} ms frame</text>`;
  const wave = svg.querySelector('.wave');
  const drawPulse = (us) => {
    const end = x(us / 1000);
    wave.setAttribute('points', `12,44 12,12 ${end},12 ${end},44 288,44`);
  };
  drawPulse(centreUs);

  slider.addEventListener('input', () => {
    const us = Number(slider.value);
    panel.touched = true;
    sim.setPulse(us);
    out.textContent = `${us} µs`;
    drawPulse(us);
  });

  const style = getComputedStyle(document.documentElement);
  const token = (name, fallback) => style.getPropertyValue(name).trim() || fallback;
  const colors = { line: token('--accent', '#5ad1ff'), grid: token('--grid', 'rgba(255,255,255,0.12)'), ink: token('--muted', '#8d99a8') };

  const drawChart = () => {
    const { width, height } = canvas;
    const history = sim.history;
    context.clearRect(0, 0, width, height);
    const peak = Math.max(10, ...history.map((sample) => Math.abs(sample.error)));
    const range = Math.ceil(peak / 30) * 30;
    const left = 86;
    const y = (value) => height / 2 - (value / range) * (height / 2 - 12);
    context.font = '500 20px "JetBrains Mono", monospace';
    context.textAlign = 'right';
    context.textBaseline = 'middle';
    context.lineWidth = 1;
    for (const value of [range, 0, -range]) {
      context.strokeStyle = colors.grid;
      context.beginPath(); context.moveTo(left, y(value)); context.lineTo(width, y(value)); context.stroke();
      context.fillStyle = colors.ink;
      context.fillText(`${value > 0 ? '+' : ''}${value}°`, left - 10, y(value));
    }
    if (history.length < 2) return;
    const step = (width - left) / (sim.historyLength - 1);
    const offset = sim.historyLength - history.length;
    context.strokeStyle = colors.line;
    context.lineWidth = 4; // 2 CSS px on the 2× canvas
    context.lineJoin = 'round';
    context.beginPath();
    history.forEach((sample, index) => {
      const px = left + (offset + index) * step;
      if (index === 0) context.moveTo(px, y(sample.error)); else context.lineTo(px, y(sample.error));
    });
    context.stroke();
  };

  const fmt = (value, digits = 1) => `${value >= 0 ? '+' : '−'}${Math.abs(value).toFixed(digits)}`;
  panel.update = () => {
    const s = sim.state;
    $('r-target').textContent = `${fmt(s.target)}°`;
    $('r-angle').textContent = `${fmt(s.angle)}°`;
    $('r-error').textContent = `${fmt(s.error)}°`;
    $('r-duty').textContent = `${fmt(s.duty * 100, 0)} %`;
    $('r-rpm').textContent = `${Math.round(Math.abs(motorRpm(s.speed))).toLocaleString('en-US')} rpm`;
    $('r-pot').textContent = `${potVoltage(s.angle).toFixed(2)} V`;
    drawChart();
  };
  /** Show a pulse value set from outside (demo or reset) without marking the slider as touched. */
  panel.show = (us) => {
    slider.value = String(us);
    out.textContent = `${Math.round(us)} µs`;
    drawPulse(us);
  };
  return panel;
}
