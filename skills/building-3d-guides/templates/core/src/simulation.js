// Simulation interface shared by the shells' "try it" / telemetry panels. A simulation is a plain class:
// state + controls + toggles + readouts + graph + logLine, driven by step(seconds) from the render loop.
// Keep the physics in pure functions (model.js) so tests and firmware ports can use them.

/** Base class: event listeners, start / stop and a status text. Subclasses add physics in step(seconds). */
export class SimulationBase {
  constructor() {
    this.listeners = new Set();
    this.state = { running: false };
    this.runLabels = ['Run', 'Stop'];
    this.controls = [];
    this.toggles = [];
    this.readouts = {};
    this.graph = null;
  }

  /** listener(text, kind) for console lines; kind 'info' | 'warn' | 'error'. Returns an unsubscribe function. */
  onEvent(listener) {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  emit(text, kind = 'info') {
    for (const listener of this.listeners) listener(text, kind);
  }

  status() {
    return this.state.running ? 'running' : 'not started';
  }

  start() {
    this.state.running = true;
    this.emit('Started.');
  }

  stop() {
    this.state.running = false;
    this.emit('Stopped.', 'warn');
  }

  /** One console line every few seconds while running. */
  logLine() {
    return '';
  }

  step() {}
}

/** Slider control description. format(value) returns the shown text. */
export function slider({ id, label, min = 0, max = 100, step = 1, get, set, format = (value) => String(value) }) {
  return { id, label, min, max, step, get, set, format };
}

/** On/off button description. `fault: true` shows it as a fault switch (red when on). */
export function toggle({ id, label, fault = false, get, set }) {
  return { id, label, fault, get, set };
}

/** Problems with a simulation object against the interface, as readable strings (empty when fine). Pure. */
export function validateSimulation(simulation) {
  const problems = [];
  const has = (name, type) => typeof simulation?.[name] === type;
  if (!simulation || typeof simulation.state !== 'object') return ['state must be an object'];
  if (!('running' in simulation.state)) problems.push('state.running is missing');
  for (const name of ['start', 'stop', 'step', 'onEvent', 'status', 'logLine']) if (!has(name, 'function')) problems.push(`${name}() is missing`);
  if (!Array.isArray(simulation.runLabels) || simulation.runLabels.length !== 2) problems.push('runLabels must be [start, stop]');
  const ids = new Set();
  for (const control of simulation.controls ?? []) {
    if (ids.has(control.id)) problems.push(`duplicate control id ${control.id}`);
    ids.add(control.id);
    for (const name of ['get', 'set', 'format']) if (typeof control[name] !== 'function') problems.push(`control ${control.id}: ${name}() is missing`);
    if (!(control.min < control.max)) problems.push(`control ${control.id}: min must be below max`);
  }
  for (const entry of simulation.toggles ?? []) {
    if (ids.has(entry.id)) problems.push(`duplicate toggle id ${entry.id}`);
    ids.add(entry.id);
    if (typeof entry.get !== 'function' || typeof entry.set !== 'function') problems.push(`toggle ${entry.id}: get() and set() are needed`);
  }
  for (const [key, value] of Object.entries(simulation.readouts ?? {})) {
    if (!Array.isArray(value) || typeof value[0] !== 'string' || typeof value[1] !== 'function') problems.push(`readout ${key} must be [LABEL, (state) => text]`);
  }
  if (simulation.graph) {
    for (const name of ['line', 'bar']) if (typeof simulation.graph[name] !== 'function') problems.push(`graph.${name}() is missing`);
    if (!(simulation.graph.minimum < simulation.graph.maximum)) problems.push('graph.minimum must be below graph.maximum');
  }
  return problems;
}
