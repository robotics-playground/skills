import { describe, expect, it } from 'vitest';
import { formatHash, parseHash, queryParam } from '../src/urlState.js';

const SCHEMA = {
  lesson: { type: 'string', default: 'intro', primary: true },
  step: { type: 'int', default: 0 },
  explode: { type: 'bool', default: false },
  zoom: { type: 'float', default: 1 },
};

describe('urlState', () => {
  it('gives the defaults for an empty hash', () => {
    expect(parseHash('', SCHEMA)).toEqual({ lesson: 'intro', step: 0, explode: false, zoom: 1 });
  });

  it('reads an old-style plain hash as the primary key', () => {
    expect(parseHash('#board', SCHEMA).lesson).toBe('board');
  });

  it('reads typed values and ignores unknown keys and bad numbers', () => {
    expect(parseHash('#board&step=3&explode=1&zoom=1.5&foo=2', SCHEMA)).toEqual({ lesson: 'board', step: 3, explode: true, zoom: 1.5 });
    expect(parseHash('#board&step=abc', SCHEMA).step).toBe(0);
  });

  it('writes only values that differ from the default, primary first', () => {
    expect(formatHash({ lesson: 'board', step: 0, explode: false, zoom: 1 }, SCHEMA)).toBe('#board');
    expect(formatHash({ lesson: 'board', step: 2, explode: true, zoom: 1 }, SCHEMA)).toBe('#board&step=2&explode=1');
  });

  it('round-trips, also with characters that need escaping', () => {
    const state = { lesson: 'a b&c', step: 4, explode: true, zoom: 0.75 };
    expect(parseHash(formatHash(state, SCHEMA), SCHEMA)).toEqual(state);
  });

  it('reads query parameters', () => {
    expect(queryParam('low', '?low=1&x=2')).toBe('1');
    expect(queryParam('low', '?x=2')).toBeNull();
  });
});
