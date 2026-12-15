import { describe, expect, it } from 'vitest';
import { contrastFailures, flatten } from '@core/contrast.js';
import { getTheme, readThemeParam, THEMES, TOKEN_KEYS } from '@core/themes.js';
import { GUIDE } from '../src/data/guide.js';

// color-mix(in srgb, a p, b) as the lesson CSS writes it (src/style.css), laid over the page first.
const mix = (tokens, a, b, p) => {
  const x = flatten(a, tokens.paper);
  const y = flatten(b, tokens.paper);
  return `rgb(${x.map((c, i) => Math.round(c * p + y[i] * (1 - p))).join(', ')})`;
};

/** Text pairs of the lesson CSS beyond the core body-text pairs: [name, fg, bg]. */
function lessonTextPairs(t) {
  const rail = t.rail === 'transparent' ? t.paper : t.rail;
  return [
    ['accent-text on paper', t.accentText, t.paper],
    ['accent-text on accent-soft (code)', t.accentText, t.accentSoft],
    ['accent-text on current step', t.accentText, mix(t, t.accent, t.card, 0.07)],
    ['on-rail on rail (nav)', t.onRail, rail],
    ['on-ink on ink (hint, tooltip, toggles)', t.onInk, t.ink],
    ['console text', t.consoleInk, t.consoleBg],
    ['comment on code', t.muted, t.codeBg],
    ['section on code', t.info, t.codeBg],
    ['value on code', t.accentText, t.codeBg],
    ['warning text', mix(t, t.danger, t.ink, 0.7), mix(t, t.danger, t.card, 0.06)],
    ['done button', mix(t, t.ok, t.ink, 0.55), mix(t, t.ok, t.card, 0.14)],
  ];
}

describe('lesson themes', () => {
  it('offers the four lesson themes, ink-toon by default', () => {
    expect(GUIDE.theme).toBe('ink-toon');
    expect(GUIDE.themes).toEqual(['ink-toon', 'workbench', 'cutaway-textbook', 'themed-map']);
    expect(readThemeParam('?theme=dark-lab', GUIDE.theme, GUIDE.themes)).toBe('ink-toon');
    for (const id of GUIDE.themes) expect(Object.keys(getTheme(id).tokens).sort(), id).toEqual([...TOKEN_KEYS].sort());
  });

  it('keeps every text colour of the lesson CSS at 4.5:1 or more in every offered theme', () => {
    for (const id of GUIDE.themes) {
      const { tokens } = THEMES[id];
      expect(JSON.stringify(contrastFailures(tokens, { extra: lessonTextPairs(tokens) })), id).toBe('[]');
    }
  });
});
