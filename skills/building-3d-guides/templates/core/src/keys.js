/** True when the event comes from a text field, so shortcut keys must not fire. */
export function isTyping(event) {
  return Boolean(event.target?.closest?.('input, textarea, select, [contenteditable]'));
}

/**
 * Keyboard shortcuts. map: { key: handler(event) } with lower-case `event.key` names, e.g.
 * { e: toggleExplode, ' ': togglePlay, arrowleft: back, escape: close }. Modifier keys are ignored
 * (Ctrl/Cmd/Alt shortcuts stay with the browser). Returns an unbind function.
 */
export function bindKeys(map, target = globalThis.window) {
  const handler = (event) => {
    if (event.ctrlKey || event.metaKey || event.altKey || isTyping(event)) return;
    const action = map[event.key.toLowerCase()];
    if (!action) return;
    // Space on a focused button would also click it.
    if (event.key === ' ' && event.target?.closest?.('button')) return;
    event.preventDefault();
    action(event);
  };
  target.addEventListener('keydown', handler);
  return () => target.removeEventListener('keydown', handler);
}
