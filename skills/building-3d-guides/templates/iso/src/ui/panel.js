// Right panel parts: stepper, step text, live state rows. Small DOM writers.
import { esc } from '../iso/primitives.js';

/** Numbered stepper with step names; done / current / pending classes. */
export function renderStepper(list, steps, current, onPick) {
  list.innerHTML = steps.map((step, i) => {
    const state = i < current ? 'done' : i === current ? 'current' : 'pending';
    return `<li class="${state}"><button data-step="${i}"${i === current ? ' aria-current="step"' : ''}><span class="dot">${i + 1}</span><span class="name">${esc(step.title)}</span></button></li>`;
  }).join('');
  for (const button of list.querySelectorAll('button[data-step]')) {
    button.addEventListener('click', () => onPick(Number(button.dataset.step)));
  }
  // Keep the current step visible when the stepper scrolls sideways (narrow screens); never scroll the page.
  const item = list.querySelector('li.current');
  if (item && list.scrollWidth > list.clientWidth) list.scrollTo({ left: item.offsetLeft - (list.clientWidth - item.clientWidth) / 2, behavior: 'smooth' });
}

const chip = (value) => {
  const item = typeof value === 'object' ? value : { text: value };
  return `<span class="chip${item.tone ? ` tone-${item.tone}` : ''}">${esc(item.text)}</span>`;
};

/** Live state card rows: { label, sub, value | chips, tone }. */
export function renderState(container, rows) {
  container.innerHTML = rows.map((row) => {
    const right = row.chips
      ? `<span class="chips">${row.chips.length ? row.chips.map(chip).join('') : '<span class="muted">empty</span>'}</span>`
      : `<span class="value">${esc(row.value ?? '–')}</span>`;
    return `<div class="state-row${row.tone ? ` tone-${row.tone}` : ''}"${row.id ? ` data-row="${esc(row.id)}"` : ''}>`
      + `<span class="label">${esc(row.label)}${row.sub ? ` <small>${esc(row.sub)}</small>` : ''}</span>${right}</div>`;
  }).join('');
}

/** Step paragraphs. */
export function renderParagraphs(container, paragraphs) {
  container.innerHTML = paragraphs.map((text) => `<p>${esc(text)}</p>`).join('');
}
