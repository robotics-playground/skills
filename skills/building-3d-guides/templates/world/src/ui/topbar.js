// Top bar: logo, search ("/"), site switcher with occupancy, live clock, simulation speed, alert bell.
import { icon } from '@core/icons.js';
import { clockText } from '../sim/selectors.js';
import { buildSearchIndex, search } from '../sim/search.js';
import { bar, escape, onActivate, setHtml } from './dom.js';

const KIND_ICON = { robot: 'robot', zone: 'rack', site: 'site', job: 'job' };

export function createTopbar(world, actions) {
  const $ = (id) => document.getElementById(id);
  $('logo').innerHTML = `<span class="logo-mark">${icon('logo', 22)}</span><span class="logo-text">Fleet Floor</span>`;
  $('search-icon').innerHTML = icon('search', 18);
  $('bell').insertAdjacentHTML('afterbegin', icon('bell', 20));

  // ---- search
  const input = $('search');
  const results = $('search-results');
  let found = [];
  let active = 0;
  const close = () => {
    results.hidden = true;
    found = [];
  };
  const showResults = () => {
    if (!input.value.trim()) {
      close();
      return;
    }
    found = search(buildSearchIndex(world, actions.state()), input.value, 8);
    active = Math.min(active, Math.max(0, found.length - 1));
    results.hidden = false;
    results.innerHTML = found.length
      ? found.map((entry, index) => `
        <div class="result ${index === active ? 'on' : ''}" role="option" data-ref="${escape(entry.ref)}">
          <span class="result-icon">${icon(KIND_ICON[entry.kind], 16)}</span>
          <span class="result-text"><b>${escape(entry.title)}</b><small>${escape(entry.subtitle)}</small></span>
          <span class="result-site">${escape(entry.site)}</span>
        </div>`).join('')
      : '<div class="result empty">Nothing found</div>';
  };
  const choose = (ref) => {
    input.value = '';
    close();
    input.blur();
    actions.select(ref);
  };
  input.addEventListener('input', () => {
    active = 0;
    showResults();
  });
  input.addEventListener('focus', showResults);
  input.addEventListener('blur', () => setTimeout(close, 150));
  input.addEventListener('keydown', (event) => {
    if (event.key === 'ArrowDown' || event.key === 'ArrowUp') {
      event.preventDefault();
      if (!found.length) return;
      active = (active + (event.key === 'ArrowDown' ? 1 : -1) + found.length) % found.length;
      showResults();
    } else if (event.key === 'Enter' && found[active]) {
      choose(found[active].ref);
    } else if (event.key === 'Escape') {
      input.value = '';
      close();
      input.blur();
    }
  });
  onActivate(results, (ref) => choose(ref));

  // ---- site switcher
  const siteButton = $('site-button');
  const siteMenu = $('site-menu');
  const toggleMenu = (open = siteMenu.hidden) => {
    siteMenu.hidden = !open;
    siteButton.setAttribute('aria-expanded', String(open));
  };
  siteButton.addEventListener('click', () => toggleMenu());
  onActivate(siteMenu, (ref) => {
    toggleMenu(false);
    actions.setSite(ref.slice(5));
  });

  // ---- simulation controls
  $('sim').innerHTML = `
    <button class="icon-button" id="pause" title="Pause / run (Space)" aria-label="Pause or run the simulation"></button>
    <button class="speed" id="speed" title="Simulation speed (.)" aria-label="Simulation speed"></button>`;
  // Mouse clicks drop focus again, so the Space shortcut keeps pausing instead of pressing the button.
  $('pause').addEventListener('click', (event) => { actions.togglePause(); if (event.detail > 0) event.currentTarget.blur(); });
  $('speed').addEventListener('click', (event) => { actions.cycleSpeed(); if (event.detail > 0) event.currentTarget.blur(); });

  // ---- alerts
  const bell = $('bell');
  const alerts = $('alerts');
  let seen = 0;
  bell.addEventListener('click', () => {
    alerts.hidden = !alerts.hidden;
    if (!alerts.hidden) seen = actions.state().nextEvent - 1;
  });
  onActivate(alerts, (ref) => {
    alerts.hidden = true;
    actions.select(ref);
  });
  document.addEventListener('pointerdown', (event) => {
    if (!event.target.closest('.site-switch')) toggleMenu(false);
    if (!event.target.closest('.bell-wrap')) alerts.hidden = true;
  });

  return {
    focusSearch() {
      input.focus();
      input.select();
    },
    closeMenus() {
      toggleMenu(false);
      alerts.hidden = true;
    },
    render(view, app) {
      $('clock').textContent = view.clock.slice(0, 5);
      const site = view.site;
      setHtml(siteButton, `
        <span class="site-code">${escape(site.code)}</span>
        <span class="site-text"><b>${escape(site.name)}</b><small>${site.occupancy} % stock · ${site.kpis.active}/${site.kpis.robots} active</small></span>
        ${icon('chevronDown', 16)}`);
      setHtml(siteMenu, `<div class="menu-title">Sites</div>${view.sites.map((entry) => `
        <div class="site-option ${entry.id === site.id ? 'on' : ''}" role="option" data-ref="site:${entry.id}" tabindex="0">
          <span class="site-code">${escape(entry.code)}</span>
          <span class="site-text"><b>${escape(entry.name)}</b><small>${entry.kpis.active}/${entry.kpis.robots} robots active · ${entry.kpis.throughput} jobs/h</small></span>
          <span class="site-occ">${bar(entry.occupancy / 100)}<small>${entry.occupancy} %</small></span>
        </div>`).join('')}`);
      setHtml($('pause'), icon(app.paused ? 'play' : 'pause', 18));
      $('pause').classList.toggle('on', app.paused);
      setHtml($('speed'), `${app.speed}×`);
      const warnings = view.events.filter((event) => event.level === 'warn' && event.id > seen).length;
      const badge = $('badge');
      badge.hidden = warnings === 0;
      badge.textContent = warnings > 9 ? '9+' : String(warnings);
      if (!alerts.hidden) {
        setHtml(alerts, `<div class="menu-title">Alerts</div>${view.events.slice(-14).reverse().map((event) => `
          <div class="alert ${event.level}" ${event.ref ? `data-ref="${escape(event.ref)}" tabindex="0"` : ''}>
            <span class="alert-icon">${icon(event.level === 'warn' ? 'warning' : 'info', 16)}</span>
            <span><b>${escape(event.text)}</b><small>${clockText(world, event.t)}</small></span>
          </div>`).join('') || '<div class="alert">No alerts yet.</div>'}`);
      }
    },
  };
}
