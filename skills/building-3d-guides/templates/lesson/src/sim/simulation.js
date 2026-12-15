import { baseCurrent, channel, LED_FULL_AMPS, saturated, supplyCurrent } from './model.js';

const CHANNELS = 2;
const FADE_TIME_CONSTANT = 0.15; // s, visual only: the eye sees PWM at 1 kHz as steady light

/**
 * Stateful simulation for the "Try it yourself" panel. The panel is generic: it reads `controls`,
 * `toggles`, `readouts`, `graph`, `status()` and `logLine()` from this class. Replace the physics, keep the shape.
 */
export class Simulation {
  constructor() {
    this.listeners = new Set();
    this.state = {
      running: false,
      mcuPowered: true,
      pulldownFitted: true,
      channels: Array.from({ length: CHANNELS }, () => ({ duty: 0.5, pinDuty: 0, ledAmps: 0, brightness: 0, shown: 0, floating: false })),
    };
    this.runLabels = ['Run firmware', 'Stop firmware'];
    this.controls = this.state.channels.map((entry, index) => ({
      id: `duty${index + 1}`,
      label: `Channel ${index + 1} duty`,
      min: 0, max: 100, step: 1,
      get: () => Math.round(entry.duty * 100),
      set: (value) => { entry.duty = value / 100; },
      format: (value) => `${value} %`,
    }));
    this.toggles = [
      { id: 'mcu', label: 'MCU off', fault: true, get: () => !this.state.mcuPowered, set: (on) => this.setMcuPowered(!on) },
      { id: 'pulldown', label: 'Remove pulldown', fault: true, get: () => !this.state.pulldownFitted, set: (on) => this.setPulldown(!on) },
    ];
    this.readouts = {
      status: ['FIRMWARE', () => this.status()],
      pin1: ['GPIO3 DUTY', (state) => `${Math.round(state.channels[0].pinDuty * 100)} %`],
      led1: ['LED 1', (state) => (state.channels[0].floating ? 'undefined' : `${(state.channels[0].ledAmps * 1000).toFixed(0)} mA`)],
      led2: ['LED 2', (state) => (state.channels[1].floating ? 'undefined' : `${(state.channels[1].ledAmps * 1000).toFixed(0)} mA`)],
      base: ['BASE CURRENT', () => `${(baseCurrent() * 1000).toFixed(1)} mA`],
      supply: ['12 V SUPPLY', (state) => `${(supplyCurrent(state.channels) * 1000).toFixed(0)} mA`],
    };
    this.graph = {
      minimum: 0, maximum: 100, unit: '%',
      line: (state) => state.channels[0].pinDuty * 100,
      bar: (state) => state.channels[1].brightness,
      levels: [],
      barLabel: 'LED 2',
    };
  }

  onEvent(listener) {
    this.listeners.add(listener);
  }

  emit(text, kind = 'info') {
    for (const listener of this.listeners) listener(text, kind);
  }

  status() {
    if (!this.state.mcuPowered) return 'MCU off';
    return this.state.running ? 'running' : 'not started';
  }

  start() {
    this.state.running = true;
    this.emit(`Firmware started. PWM on GPIO3 and GPIO4. Base current ${(baseCurrent() * 1000).toFixed(1)} mA.`);
    if (!saturated(LED_FULL_AMPS)) this.emit('Base current too small for a hard-on switch at full LED current.', 'error');
  }

  stop() {
    this.state.running = false;
    this.emit('Firmware stopped. Pins float; the pulldowns hold the LEDs off.', 'warn');
  }

  setMcuPowered(on) {
    this.state.mcuPowered = on;
    this.emit(on ? 'MCU powered.' : 'MCU off: pins float.', on ? 'info' : 'warn');
  }

  setPulldown(fitted) {
    this.state.pulldownFitted = fitted;
    this.emit(fitted ? 'Pulldown fitted.' : 'Pulldown removed: a floating base can switch the LED on by noise.', fitted ? 'info' : 'warn');
  }

  logLine(state) {
    return state.channels.map((entry, index) => `CH${index + 1} ${Math.round(entry.pinDuty * 100)} % ${(entry.ledAmps * 1000).toFixed(0)} mA`).join('  ');
  }

  step(seconds) {
    const { state } = this;
    const blend = 1 - Math.exp(-seconds / FADE_TIME_CONSTANT);
    for (const entry of state.channels) {
      Object.assign(entry, channel({ duty: entry.duty, mcuPowered: state.mcuPowered, running: state.running, pulldownFitted: state.pulldownFitted }));
      entry.shown += (entry.brightness - entry.shown) * blend;
    }
  }
}
