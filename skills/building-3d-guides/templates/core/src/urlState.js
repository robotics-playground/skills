// View state in the URL hash, so a view can be shared: `#board&step=3&explode=1`.
// The primary key (e.g. lesson) is written as a bare value first; other keys as name=value.
// A plain old-style hash such as `#board` still parses. Defaults are left out when writing.

/**
 * Schema: { key: { type: 'string' | 'int' | 'float' | 'bool', default, primary?: true } }.
 * At most one key is primary.
 */
function primaryKey(schema) {
  return Object.keys(schema).find((key) => schema[key].primary) ?? null;
}

function decode(type, raw, fallback) {
  if (raw === undefined || raw === null) return fallback;
  if (type === 'int') {
    const value = Number.parseInt(raw, 10);
    return Number.isFinite(value) ? value : fallback;
  }
  if (type === 'float') {
    const value = Number.parseFloat(raw);
    return Number.isFinite(value) ? value : fallback;
  }
  if (type === 'bool') return raw === '1' || raw === 'true' || raw === '';
  return raw;
}

function encode(type, value) {
  if (type === 'bool') return value ? '1' : '0';
  return String(value);
}

/** Parse a hash ('#…' or '…') into a full state object with defaults. Pure. */
export function parseHash(hash, schema) {
  const state = Object.fromEntries(Object.entries(schema).map(([key, spec]) => [key, spec.default]));
  const text = (hash ?? '').replace(/^#/, '');
  if (!text) return state;
  const primary = primaryKey(schema);
  for (const [index, token] of text.split('&').entries()) {
    if (!token) continue;
    const at = token.indexOf('=');
    const name = at < 0 ? (index === 0 ? primary : token) : decodeURIComponent(token.slice(0, at));
    const raw = at < 0 ? (index === 0 ? decodeURIComponent(token) : '') : decodeURIComponent(token.slice(at + 1));
    if (!name || !(name in schema)) continue;
    state[name] = decode(schema[name].type, raw, schema[name].default);
  }
  return state;
}

/** Hash text ('#…') for a state. Keys equal to their default are left out. Pure. */
export function formatHash(state, schema) {
  const primary = primaryKey(schema);
  const parts = [];
  if (primary && state[primary] !== undefined && state[primary] !== null) parts.push(encodeURIComponent(encode(schema[primary].type, state[primary])));
  for (const [key, spec] of Object.entries(schema)) {
    if (key === primary) continue;
    const value = state[key];
    if (value === undefined || value === spec.default) continue;
    parts.push(`${encodeURIComponent(key)}=${encodeURIComponent(encode(spec.type, value))}`);
  }
  return parts.length ? `#${parts.join('&')}` : '';
}

/** Read the current URL hash with a schema. */
export function readUrlState(schema, target = globalThis.location) {
  return parseHash(target?.hash ?? '', schema);
}

/**
 * Write state to the URL hash. `replace` (default) uses history.replaceState: no history entry and no
 * hashchange event, so writing from a state change cannot loop. Returns the hash written.
 */
export function writeUrlState(state, schema, { replace = true } = {}) {
  const hash = formatHash(state, schema);
  try {
    const url = `${location.pathname}${location.search}${hash}`;
    if (replace) history.replaceState(history.state, '', url); else history.pushState(history.state, '', url);
  } catch {
    // Sandboxed frames can block history; the view still works, it is only not shareable.
  }
  return hash;
}

/** Value of a query parameter (`?low=1`), or null. */
export function queryParam(name, search = globalThis.location?.search ?? '') {
  return new URLSearchParams(search).get(name);
}
