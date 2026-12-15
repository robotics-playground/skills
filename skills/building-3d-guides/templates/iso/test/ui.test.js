import { describe, expect, it } from 'vitest';
import { lessons } from '../src/data/course.js';
import { highlightPython, lineActive } from '../src/ui/code.js';
import { buildIndex, searchIndex } from '../src/ui/search.js';

describe('code card', () => {
  it('highlights keywords, strings, numbers and comments, and escapes HTML', () => {
    const html = highlightPython("def tick(self):  # a < b");
    expect(html).toContain('<span class="tok-key">def</span>');
    expect(html).toContain('<span class="tok-name">tick</span>');
    expect(html).toContain('<span class="tok-comment"># a &lt; b</span>');
    expect(highlightPython("x = f'hi {n}' + 10")).toContain('<span class="tok-string">f&#39;hi {n}&#39;</span>');
    expect(highlightPython('x = 10')).toContain('<span class="tok-number">10</span>');
  });

  it('knows which lines are active', () => {
    expect(lineActive(5, [[1, 2], [5, 7]])).toBe(true);
    expect(lineActive(3, [[1, 2], [5, 7]])).toBe(false);
  });
});

describe('search', () => {
  const index = buildIndex(lessons);

  it('indexes every lesson and step', () => {
    expect(index).toHaveLength(lessons.length + lessons.reduce((sum, lesson) => sum + lesson.steps.length, 0));
  });

  it('finds steps by words in their text, title hits first', () => {
    const results = searchIndex(index, 'queue');
    expect(results.length).toBeGreaterThan(0);
    expect(results[0].title.toLowerCase()).toContain('queue');
    expect(searchIndex(index, 'zzzz')).toEqual([]);
    expect(searchIndex(index, '').every((entry) => entry.step === null)).toBe(true);
  });
});
