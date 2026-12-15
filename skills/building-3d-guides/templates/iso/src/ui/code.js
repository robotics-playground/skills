// Code card: a tiny Python highlighter (pure) and the line list with active lines.
import { esc } from '../iso/primitives.js';
import { codeLines } from '../data/helpers.js';

const KEYWORDS = new Set(['import', 'from', 'class', 'def', 'return', 'if', 'else', 'elif', 'for', 'while', 'in', 'not',
  'and', 'or', 'try', 'except', 'as', 'with', 'pass', 'lambda', 'None', 'True', 'False', 'self', 'yield', 'raise']);
const TOKEN = /(#.*$)|([fbr]?'(?:[^'\\]|\\.)*'|[fbr]?"(?:[^"\\]|\\.)*")|(\b\d+(?:\.\d+)?\b)|([A-Za-z_][A-Za-z0-9_]*)|(\s+)|(.)/g;

/** One Python line → HTML with <span class="tok-…"> around comments, strings, numbers, keywords, names. Pure. */
export function highlightPython(line) {
  let html = '';
  let previous = '';
  for (const match of line.matchAll(TOKEN)) {
    const [text, comment, string, number, word] = match;
    if (comment) html += `<span class="tok-comment">${esc(text)}</span>`;
    else if (string) html += `<span class="tok-string">${esc(text)}</span>`;
    else if (number) html += `<span class="tok-number">${esc(text)}</span>`;
    else if (word && KEYWORDS.has(word)) html += `<span class="tok-key">${esc(text)}</span>`;
    else if (word && (previous === 'def' || previous === 'class')) html += `<span class="tok-name">${esc(text)}</span>`;
    else html += esc(text);
    if (word) previous = word;
  }
  return html;
}

/** True when 1-based `line` is inside one of the [first, last] ranges. Pure. */
export function lineActive(line, ranges) {
  return ranges.some(([first, last]) => line >= first && line <= last);
}

/** Fill the <pre> once per lesson. */
export function renderCode(pre, text) {
  pre.innerHTML = codeLines(text)
    .map((line, i) => `<span class="code-line" data-line="${i + 1}"><span class="ln">${i + 1}</span><span class="lc">${highlightPython(line) || ' '}</span></span>`)
    .join('');
}

/** Mark active lines and scroll the first one into view inside the card (not the page). */
export function markLines(pre, ranges) {
  let first = null;
  for (const element of pre.querySelectorAll('.code-line')) {
    const on = lineActive(Number(element.dataset.line), ranges);
    element.classList.toggle('active', on);
    if (on && !first) first = element;
  }
  if (first) {
    const top = first.offsetTop - pre.clientHeight * 0.25;
    pre.scrollTo({ top: Math.max(0, top), behavior: 'smooth' });
  }
}
