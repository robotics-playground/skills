// View state in the URL query, so any view can be shared:
//   ?mode=xray&view=side&on=power,dims,explode&speed=1.5&target=180,-40,60
// Pure parse / format; main.js writes it with history.replaceState (no reload, no history spam).
// Keys not listed here (for example `low` of core/quality.js) are kept as they are.

export const MODES = ['shaded', 'line', 'xray'];
export const VIEWS = ['iso', 'front', 'side', 'top'];
/** Every on/off switch of the tour, in panel order. */
export const TOGGLES = ['power', 'gripper', 'camera', 'led', 'demo', 'labels', 'dims', 'explode', 'hover', 'section'];
export const DEFAULT_ON = ['power', 'camera', 'led', 'labels', 'hover'];
export const SPEED = { min: 0.25, max: 2, default: 1 };

export function defaultViewState() {
  return { mode: 'shaded', view: 'iso', on: new Set(DEFAULT_ON), speed: SPEED.default, target: null };
}

const clampSpeed = (value) => Math.min(SPEED.max, Math.max(SPEED.min, value));

/** Parse a query string ('?a=b' or 'a=b'). Unknown values fall back to the defaults. */
export function parseViewState(search = '') {
  const params = new URLSearchParams(search);
  const state = defaultViewState();
  const mode = params.get('mode');
  if (MODES.includes(mode)) state.mode = mode;
  const view = params.get('view');
  if (VIEWS.includes(view)) state.view = view;
  if (params.has('on')) {
    state.on = new Set(params.get('on').split(',').map((name) => name.trim()).filter((name) => TOGGLES.includes(name)));
  }
  const speed = Number.parseFloat(params.get('speed'));
  if (Number.isFinite(speed)) state.speed = clampSpeed(speed);
  const target = (params.get('target') ?? '').split(',').map(Number);
  if (target.length === 3 && target.every(Number.isFinite)) state.target = { x: target[0], y: target[1], z: target[2] };
  return state;
}

const sameSet = (a, b) => a.size === b.size && [...a].every((item) => b.has(item));

/**
 * Query string ('?…' or '') for a state. Defaults are left out. `keep` is an existing query whose other keys
 * (e.g. `low`) are preserved.
 */
export function formatViewState(state, keep = '') {
  const params = new URLSearchParams(keep);
  for (const key of ['mode', 'view', 'on', 'speed', 'target']) params.delete(key);
  const defaults = defaultViewState();
  if (state.mode !== defaults.mode) params.set('mode', state.mode);
  if (state.view !== defaults.view) params.set('view', state.view);
  if (!sameSet(state.on, defaults.on)) params.set('on', TOGGLES.filter((name) => state.on.has(name)).join(','));
  if (state.speed !== defaults.speed) params.set('speed', String(clampSpeed(state.speed)));
  if (state.target) params.set('target', [state.target.x, state.target.y, state.target.z].map((value) => Math.round(value)).join(','));
  const text = params.toString().replace(/%2C/g, ',');
  return text ? `?${text}` : '';
}
