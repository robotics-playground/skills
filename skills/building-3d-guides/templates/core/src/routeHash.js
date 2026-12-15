// Path-style URL hash: `#/<segment>/<segment>`, e.g. `#/qos/3` (lesson, step). No DOM needed for the pure parts.
// Use it when a view is a path (course → lesson → step); urlState.js fits key=value views better.

/** Segments of a hash ('#/a/b', '#a/b', '/a/b/'), decoded; empty segments dropped. Pure. */
export function parseRoute(hash) {
  return String(hash ?? '')
    .replace(/^#/, '')
    .split('/')
    .filter(Boolean)
    .map((segment) => {
      try {
        return decodeURIComponent(segment);
      } catch {
        return segment;
      }
    });
}

/** Hash text '#/a/b' for segments (numbers allowed); null/undefined/'' segments are skipped. Pure. */
export function formatRoute(segments) {
  const parts = segments.filter((segment) => segment !== null && segment !== undefined && segment !== '');
  return parts.length ? `#/${parts.map((segment) => encodeURIComponent(String(segment))).join('/')}` : '';
}

/**
 * Write a route to the address bar. `replace` (default) uses history.replaceState: no history entry, no
 * hashchange event, so writing from a state change cannot loop. Returns the hash written.
 */
export function writeRoute(segments, { replace = true } = {}) {
  const hash = formatRoute(segments);
  try {
    const url = `${location.pathname}${location.search}${hash}`;
    if (replace) history.replaceState(history.state, '', url); else history.pushState(history.state, '', url);
  } catch {
    // Sandboxed frames can block history; the view still works, it is only not shareable.
  }
  return hash;
}
