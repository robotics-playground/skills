import { SOURCES, SPEC_SHEET } from '../data/servo.js';

// DOM for the story: fact cards (one per stop, all in the page so every fact is reachable as text), the
// progress rail with stop names, the scroll spacers and the key map dialog.

const pad = (n) => String(n).padStart(2, '0');

/** Key map shown by `?`. [keys, action]. */
export const KEY_MAP = [
  ['↓ · PageDown · Space', 'Next stop'],
  ['↑ · PageUp', 'Previous stop'],
  ['Home · End', 'First / last stop'],
  ['1 – 8', 'Jump to a stop'],
  ['M', 'Sound on / off (off by default)'],
  ['?', 'This key map'],
  ['Esc', 'Close'],
];

function factHtml(fact) {
  return `<div class="fact"><div class="fact-number"><b>${fact.value}</b><span>${fact.unit}</span></div>`
    + `<div class="fact-label">${fact.label}</div><div class="fact-source">Source: ${fact.source}</div></div>`;
}

function specHtml() {
  const rows = SPEC_SHEET.map(([label, value, source]) => `<tr><th scope="row">${label}</th><td>${value}</td><td>${SOURCES[source]}</td></tr>`).join('');
  return `<table class="spec"><caption>Spec sheet</caption><thead><tr><th scope="col">Item</th><th scope="col">Value</th><th scope="col">Source</th></tr></thead><tbody>${rows}</tbody></table>`;
}

/** Build every card. Returns the card elements (index = stop). */
export function renderCards(container, stops) {
  container.replaceChildren();
  return stops.map((stop, index) => {
    const card = document.createElement('article');
    card.className = `card${stop.interactive || stop.spec ? ' card-wide' : ''}`;
    card.id = `card-${stop.id}`;
    card.dataset.stop = String(index);
    card.innerHTML = `<p class="kicker"><span>${pad(index + 1)} / ${pad(stops.length)}</span> ${stop.name}</p>`
      + `<h2>${stop.title}</h2><p class="body">${stop.body}</p>${factHtml(stop.fact)}`
      + (stop.interactive === 'control' ? '<div class="control" id="control"></div>' : '')
      + (stop.spec ? specHtml() : '');
    card.inert = true;
    container.append(card);
    return card;
  });
}

/** Rail of stop buttons. `onPick(index)`. Returns the buttons. */
export function renderRail(nav, stops, onPick) {
  nav.replaceChildren();
  const list = document.createElement('ol');
  const buttons = stops.map((stop, index) => {
    const item = document.createElement('li');
    const button = document.createElement('button');
    button.type = 'button';
    button.innerHTML = `<span class="rail-name">${stop.name}</span><span class="rail-dot" aria-hidden="true"></span>`;
    button.setAttribute('aria-label', `Stop ${index + 1}: ${stop.name}`);
    button.addEventListener('click', () => onPick(index));
    item.append(button);
    list.append(item);
    return button;
  });
  const fill = document.createElement('span');
  fill.className = 'rail-fill';
  fill.setAttribute('aria-hidden', 'true');
  nav.append(fill, list);
  return { buttons, fill };
}

/** One full-height spacer section per stop (scroll-snap targets). */
export function renderSpacers(main, stops) {
  main.replaceChildren(...stops.map((stop) => {
    const section = document.createElement('section');
    section.className = 'spacer';
    section.id = stop.id;
    section.setAttribute('aria-label', stop.title);
    return section;
  }));
}

export function renderHelp(dialog) {
  const rows = KEY_MAP.map(([keys, action]) => `<tr><th scope="row"><kbd>${keys}</kbd></th><td>${action}</td></tr>`).join('');
  dialog.innerHTML = `<div class="help-card"><h2 id="help-title">Keys</h2><table>${rows}</table>`
    + '<p>Scroll with the wheel, a trackpad or touch. The address keeps the stop (<code>#gears</code>), so you can share it.</p>'
    + '<button type="button" class="help-close" data-close>Close</button></div>';
}

/** Mark stop `index` active on cards and rail. */
export function setActiveStop(index, cards, rail) {
  cards.forEach((card, i) => {
    const active = i === index;
    card.classList.toggle('is-active', active);
    card.classList.toggle('is-before', i < index);
    card.inert = !active;
    card.setAttribute('aria-hidden', String(!active));
  });
  rail.buttons.forEach((button, i) => {
    button.classList.toggle('is-active', i === index);
    button.classList.toggle('is-done', i < index);
    if (i === index) button.setAttribute('aria-current', 'step'); else button.removeAttribute('aria-current');
  });
}
