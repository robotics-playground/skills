// Text contrast (WCAG 2.x) for theme tokens. Pure: no DOM. Colours are '#rgb', '#rrggbb' or 'rgb(a)(r, g, b[, a])';
// a translucent colour is laid over `backdrop` first (a glass card over the page), then over white.

/** [r, g, b, a] (0..255, alpha 0..1) of a CSS colour string. Throws on anything else. */
export function parseColor(value) {
  const text = String(value).trim().toLowerCase();
  const hex = text.match(/^#([0-9a-f]{3}|[0-9a-f]{6})$/);
  if (hex) {
    const digits = hex[1].length === 3 ? [...hex[1]].map((c) => c + c).join('') : hex[1];
    return [0, 2, 4].map((i) => parseInt(digits.slice(i, i + 2), 16)).concat(1);
  }
  const rgb = text.match(/^rgba?\(([^)]+)\)$/);
  if (rgb) {
    const [r, g, b, a = 1] = rgb[1].split(',').map((part) => Number(part.trim()));
    if ([r, g, b, a].every(Number.isFinite)) return [r, g, b, a];
  }
  throw new Error(`Cannot read colour "${value}"`);
}

/** Opaque [r, g, b] of `color` laid over `backdrop` (itself laid over white when translucent). */
export function flatten(color, backdrop = '#ffffff') {
  const [r, g, b, a] = typeof color === 'string' ? parseColor(color) : color;
  if (a >= 1) return [r, g, b];
  const under = flatten(backdrop, '#ffffff');
  return [r, g, b].map((channel, i) => channel * a + under[i] * (1 - a));
}

/** Relative luminance 0..1 of an opaque [r, g, b]. */
export function luminance([r, g, b]) {
  const linear = (channel) => {
    const c = channel / 255;
    return c <= 0.03928 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4;
  };
  return 0.2126 * linear(r) + 0.7152 * linear(g) + 0.0722 * linear(b);
}

/** Contrast ratio 1..21 of text `fg` on `bg`; translucent `bg` is laid over `backdrop`, translucent `fg` over the result. */
export function contrastRatio(fg, bg, backdrop = '#ffffff') {
  const base = flatten(bg, backdrop);
  const text = flatten(fg, `rgb(${base.join(',')})`);
  const [a, b] = [luminance(text), luminance(base)].sort((x, y) => y - x);
  return (a + 0.05) / (b + 0.05);
}

/**
 * Body-text pairs every theme must pass at 4.5:1: [name, fg, bg, backdrop?] from theme tokens (translucent
 * colours are laid over the page unless a pair names its own backdrop). `extra` adds shell pairs in the same form.
 */
export function bodyTextPairs(tokens, extra = []) {
  return [
    ['ink on card', tokens.ink, tokens.card],
    ['muted on card', tokens.muted, tokens.card],
    ['ink on paper', tokens.ink, tokens.paper],
    ['muted on paper', tokens.muted, tokens.paper],
    ['on-accent on accent', tokens.onAccent, tokens.accent],
    ['accent-text on card', tokens.accentText, tokens.card],
    ['on-chip on chip', tokens.onChip, tokens.chip],
    ...extra,
  ];
}

/** Opaque 'rgb(r, g, b)' of the card as seen over the page: the backdrop for things drawn on a card. */
export function cardOverPaper(tokens) {
  return `rgb(${flatten(tokens.card, tokens.paper).map((c) => Math.round(c)).join(', ')})`;
}

/** Pairs below `min` as [{ name, ratio }]; the page (`tokens.paper`) is the default backdrop of translucent colours. */
export function contrastFailures(tokens, { min = 4.5, extra = [] } = {}) {
  return bodyTextPairs(tokens, extra)
    .map(([name, fg, bg, backdrop = tokens.paper]) => ({ name, ratio: Number(contrastRatio(fg, bg, backdrop).toFixed(2)) }))
    .filter(({ ratio }) => ratio < min);
}
