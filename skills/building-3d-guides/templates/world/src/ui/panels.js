// KPI cards, inspector, job tracker and ops table. They only read the derived view (src/sim/selectors.js)
// and the state; selecting anything goes through `actions.select(ref)`.
import { countUp } from '@core/countUp.js';
import { icon } from '@core/icons.js';
import { clockText, jobCode, jobSteps, JOB_KIND, JOB_STATUS, ROBOT_STATUS } from '../sim/selectors.js';
import { bar, batteryTone, duration, escape, onActivate, pill, setHtml, syncRows } from './dom.js';

const ZONE_ICON = { rack: 'rack', station: 'station', staging: 'staging', charger: 'bolt', conveyor: 'conveyor' };
const ZONE_KIND = { rack: 'Rack', station: 'Pick station', staging: 'Staging bay', charger: 'Charger', conveyor: 'Conveyor' };
const link = (ref, text) => `<button class="link" data-ref="${escape(ref)}">${escape(text)}</button>`;
const row = (label, value) => `<div class="kv"><span>${escape(label)}</span><b>${value}</b></div>`;

// ---------------------------------------------------------------- KPI cards

export function createKpis(element) {
  const cards = [
    { key: 'throughput', icon: 'pulse', label: 'Throughput', unit: 'jobs/h' },
    { key: 'robots', icon: 'robot', label: 'Robots active', unit: '' },
    { key: 'onTime', icon: 'clock', label: 'On-time jobs', unit: '%' },
  ];
  element.innerHTML = cards.map((card) => `
    <div class="kpi card" data-kpi="${card.key}">
      <span class="kpi-icon">${icon(card.icon, 20)}</span>
      <div class="kpi-body">
        <div class="kpi-label">${card.label}</div>
        <div class="kpi-value"><b data-v></b><span data-u>${card.unit}</span></div>
        <div class="kpi-sub" data-s></div>
      </div>
    </div>`).join('');
  const part = (key, name) => element.querySelector(`[data-kpi="${key}"] [data-${name}]`);
  return {
    render(view) {
      const k = view.kpis;
      countUp(part('throughput', 'v'), k.throughput);
      setHtml(part('throughput', 's'), `${k.finished} done · last ${Math.round(Math.min(view.t, 900) / 60)} min`);
      countUp(part('robots', 'v'), k.active);
      setHtml(part('robots', 'u'), `/ ${k.robots}`);
      setHtml(part('robots', 's'), `${k.charging} charging · ${k.idle} idle`);
      countUp(part('onTime', 'v'), k.onTime, { format: (n) => n.toFixed(1) });
      setHtml(part('onTime', 's'), `within 3 min · ${k.queued} queued`);
    },
  };
}

// ---------------------------------------------------------------- inspector

function siteBody(view, state, world) {
  const site = view.sites.find((candidate) => candidate.id === view.selectedSite) ?? view.site;
  const k = site.kpis;
  const racks = world.ZONES.filter((zone) => zone.site === site.id && zone.kind === 'rack');
  const stations = world.ZONES.filter((zone) => zone.site === site.id && zone.kind === 'station');
  const chargers = view.chargers.filter((charger) => charger.site === site.id);
  return `
    <div class="pill-row">${pill('Operational', 'green')}<span class="muted">${escape(site.kind)}</span></div>
    <div class="stat-grid">
      <div><small>Rack stock</small><b>${k.stock}</b><span>/ ${k.capacity} totes</span></div>
      <div><small>Jobs / h</small><b>${k.throughput}</b><span>${k.queued} queued</span></div>
      <div><small>Robots</small><b>${k.active}/${k.robots}</b><span>${k.charging} charging</span></div>
      <div><small>Chargers</small><b>${chargers.filter((charger) => charger.status === 'Free').length}/${chargers.length}</b><span>free</span></div>
    </div>
    <div class="block-title">Stock ${k.percent} %</div>${bar(k.percent / 100, 'wide')}
    ${stations.length ? `<div class="block-title">Pick stations</div><ul class="list">${stations.map((zone) => {
      const z = state.zones[zone.id];
      return `<li>${link(`zone:${zone.id}`, zone.name)}<span>${z.totes} on hand · ${z.processed} done</span>${z.starved ? pill('Waiting', 'amber') : pill('Picking', 'green')}</li>`;
    }).join('')}</ul>` : ''}
    <div class="block-title">Racks</div><ul class="list">${racks.map((zone) => {
      const z = state.zones[zone.id];
      const fill = z.totes / zone.capacity;
      return `<li>${link(`zone:${zone.id}`, zone.name)}${bar(fill, fill < 0.25 ? 'amber' : '')}<span>${z.totes}/${zone.capacity}</span></li>`;
    }).join('')}</ul>`;
}

function robotBody(view, state, world, id) {
  const robotRow = view.robots.find((candidate) => candidate.id === id);
  const robot = state.robots.find((candidate) => candidate.id === id);
  const spec = world.ROBOTS.find((candidate) => candidate.id === id);
  const job = robot.jobId === null ? null : state.jobs.find((candidate) => candidate.id === robot.jobId);
  return `
    <div class="pill-row">${pill(robotRow.status, robotRow.tone)}<span class="muted">${escape(robotRow.location)}</span></div>
    <div class="battery"><span>${icon('battery', 16)} Battery</span><b>${Math.round(robot.battery)} %</b>${bar(robot.battery / 100, batteryTone(robot.battery))}</div>
    ${job ? `<div class="block-title">Current job</div>
      <div class="job-mini">${link(`job:${job.id}`, jobCode(job.id))}<span>${escape(JOB_KIND[job.kind])}</span>${pill(JOB_STATUS[job.status].label, JOB_STATUS[job.status].tone)}</div>
      <div class="muted small">${escape(world.zones.get(job.from).name)} → ${escape(world.zones.get(job.to).name)}</div>${bar(robotRow.progress, 'wide')}` : ''}
    ${row('Model', escape(spec.model))}
    ${row('Speed', `${robot.v.toFixed(2)} m/s`)}
    ${row('Carrying', robot.carrying ? `${robot.carrying} tote${robot.carrying > 1 ? 's' : ''}` : 'empty')}
    ${row('Route left', `${(robot.route.length * world.CELL).toFixed(1)} m`)}
    ${row('Odometer', `${(robot.odometer / 1000).toFixed(2)} km`)}
    ${row('Home', escape(world.zones.get(spec.home).name))}
    ${robot.chargerId ? row('Charger', link(`zone:${robot.chargerId}`, world.zones.get(robot.chargerId).name)) : ''}
    ${robot.waited > 1 ? `<div class="note warn">${icon('warning', 14)} Waiting for ${escape(robot.blockedBy ?? 'traffic')} · ${robot.waited.toFixed(0)} s</div>` : ''}`;
}

function jobBody(view, state, world, id) {
  const job = state.jobs.find((candidate) => candidate.id === Number(id));
  if (!job) return '<p class="muted">This job left the history.</p>';
  const status = JOB_STATUS[job.status];
  const age = (job.doneAt ?? state.t) - job.createdAt;
  const late = age > world.RULES.onTimeSeconds;
  return `
    <div class="pill-row">${pill(status.label, status.tone)}${late ? pill('Late', 'red') : pill('On time', 'green')}</div>
    ${row('Type', escape(JOB_KIND[job.kind]))}
    ${row('From', link(`zone:${job.from}`, world.zones.get(job.from).name))}
    ${row('To', link(`zone:${job.to}`, world.zones.get(job.to).name))}
    ${row('Totes', job.qty)}
    ${row('Robot', job.robotId ? link(`robot:${job.robotId}`, job.robotId) : 'waiting for a robot')}
    ${row('Created', clockText(world, job.createdAt))}
    ${row(job.doneAt ? 'Took' : 'Age', duration(age))}
    ${job.doneAt ? row('Done', clockText(world, job.doneAt)) : ''}`;
}

function zoneBody(view, state, world, id) {
  const zone = world.zones.get(id);
  const z = state.zones[id];
  const jobs = state.jobs.filter((job) => (job.from === id || job.to === id) && job.status !== 'done').slice(0, 5);
  const jobList = jobs.length ? `<div class="block-title">Open jobs</div><ul class="list">${jobs.map((job) => `<li>${link(`job:${job.id}`, jobCode(job.id))}<span>${job.from === id ? 'out' : 'in'} · ${escape(job.robotId ?? 'queued')}</span>${pill(JOB_STATUS[job.status].label, JOB_STATUS[job.status].tone)}</li>`).join('')}</ul>` : '';
  if (zone.kind === 'charger') {
    const charger = view.chargers.find((candidate) => candidate.id === id);
    return `
      <div class="pill-row">${pill(charger.status, charger.tone)}<span class="muted">for ${zone.serves === 'tugger' ? 'the tugger' : 'tote AMRs'}</span></div>
      ${charger.robot ? `<div class="battery"><span>${link(`robot:${charger.robot}`, charger.robot)}</span><b>${Math.round(charger.battery)} %</b>${bar(charger.battery / 100, batteryTone(charger.battery))}</div>` : ''}
      ${row('Sessions today', charger.sessions)}
      ${row('Energy delivered', `${charger.energyKwh.toFixed(2)} kWh`)}
      ${row('Charge rate', `${Math.round(zone.rate * 60)} %/min`)}
      ${charger.sessionSeconds !== null ? row('This session', duration(charger.sessionSeconds)) : ''}`;
  }
  if (zone.kind === 'conveyor') {
    return `${row('Cartons on the belt', state.conveyor.length)}${row('Cartons today', state.totals.boxes)}${row('Belt speed', '1.0 m/s')}`;
  }
  const head = zone.kind === 'station'
    ? `<div class="pill-row">${z.starved ? pill('Waiting for totes', 'amber') : pill('Picking', 'green')}</div>
       ${row('Totes on hand', `${z.totes} / ${zone.capacity}`)}${row('Totes on the way', z.inbound)}${row('Totes picked', z.processed)}
       <div class="block-title">Current tote ${Math.round(z.progress * 100)} %</div>${bar(z.progress, 'wide')}`
    : `<div class="block-title">${z.totes} / ${zone.capacity} totes</div>${bar(z.totes / zone.capacity, 'wide')}
       ${row('Reserved for jobs', z.reserved)}${row('On the way in', z.inbound)}`;
  const [col, row2] = zone.access ?? [0, 0];
  return `${head}${zone.access ? row('Robot stop', `lane ${col}/${row2}`) : ''}${jobList}`;
}

/** Selection key -> { kind, id }. */
export const parseRef = (ref) => {
  if (!ref) return null;
  const at = ref.indexOf(':');
  return { kind: ref.slice(0, at), id: ref.slice(at + 1) };
};

export function createInspector(element, world, actions) {
  element.innerHTML = '<div class="inspector-head" id="inspector-head"></div><div class="inspector-body" id="inspector-body"></div>';
  const head = element.querySelector('#inspector-head');
  const body = element.querySelector('#inspector-body');
  onActivate(element, (ref) => {
    if (ref === 'action:close') actions.select(null);
    else if (ref === 'action:focus') actions.focus();
    else actions.select(ref);
  });
  return {
    render(view, state, selected) {
      const parsed = parseRef(selected) ?? { kind: 'site', id: view.siteId };
      let kindLabel;
      let title;
      let iconName;
      let html;
      if (parsed.kind === 'robot') {
        const spec = world.ROBOTS.find((candidate) => candidate.id === parsed.id);
        kindLabel = `${spec.kind === 'tugger' ? 'Tugger' : 'Tote AMR'} · ${world.SITES.find((site) => site.id === spec.site).code}`;
        title = parsed.id;
        iconName = spec.kind === 'tugger' ? 'tugger' : 'robot';
        html = robotBody(view, state, world, parsed.id);
      } else if (parsed.kind === 'job') {
        const job = state.jobs.find((candidate) => candidate.id === Number(parsed.id));
        kindLabel = `Job · ${job ? world.SITES.find((site) => site.id === job.site).code : ''}`;
        title = jobCode(parsed.id);
        iconName = 'job';
        html = jobBody(view, state, world, parsed.id);
      } else if (parsed.kind === 'zone') {
        const zone = world.zones.get(parsed.id);
        kindLabel = `${ZONE_KIND[zone.kind]} · ${zone.id}`;
        title = zone.name;
        iconName = ZONE_ICON[zone.kind];
        html = zoneBody(view, state, world, parsed.id);
      } else {
        const site = world.SITES.find((candidate) => candidate.id === parsed.id);
        kindLabel = `Site · ${site.code}`;
        title = site.name;
        iconName = 'site';
        html = siteBody({ ...view, selectedSite: site.id }, state, world);
      }
      const closable = Boolean(selected) && parsed.kind !== 'site';
      setHtml(head, `
        <span class="inspector-icon">${icon(iconName, 20)}</span>
        <div class="inspector-title"><small>${escape(kindLabel)}</small><h2>${escape(title)}</h2></div>
        <button class="icon-button" data-ref="action:focus" title="Fly to it (F)" aria-label="Fly to it">${icon('target', 18)}</button>
        ${closable ? `<button class="icon-button" data-ref="action:close" title="Close (Esc)" aria-label="Close">${icon('close', 18)}</button>` : ''}`);
      setHtml(body, html);
    },
  };
}

// ---------------------------------------------------------------- job tracker

export function createTracker(element, world, actions) {
  element.innerHTML = `
    <div class="tracker-head"><h3>${icon('route', 18)} Job tracking</h3><span class="muted small" id="tracker-note"></span></div>
    <div class="tracker-main"><ol class="stepper" id="stepper"></ol><div class="job-card" id="job-card"></div></div>`;
  const note = element.querySelector('#tracker-note');
  const stepper = element.querySelector('#stepper');
  const card = element.querySelector('#job-card');
  onActivate(element, (ref) => actions.select(ref));
  return {
    /** `job` is the job to show (picked by main.js from the selection), `auto` true when nobody chose it. */
    render(view, state, job, auto) {
      if (!job) {
        setHtml(note, 'no job at this site yet');
        setHtml(stepper, '');
        setHtml(card, '<p class="muted">Jobs appear here when the fleet starts work.</p>');
        return;
      }
      setHtml(note, auto ? 'latest job at this site' : 'selected');
      const steps = jobSteps(world, state, job);
      setHtml(stepper, steps.map((stepInfo) => {
        const time = stepInfo.at === null ? '–' : `${stepInfo.eta ? 'ETA ' : ''}${clockText(world, stepInfo.at).slice(0, 8)}`;
        return `<li class="${stepInfo.state}"><span class="dot">${stepInfo.state === 'done' ? icon('check', 12) : ''}</span><b>${stepInfo.label}</b><small>${time}</small></li>`;
      }).join(''));
      const status = JOB_STATUS[job.status];
      const left = job.status === 'done' ? `took ${duration(job.doneAt - job.createdAt)}` : `≈ ${duration(Math.max(0, steps[4].at - state.t))} left`;
      setHtml(card, `
        <div class="job-card-top"><button class="link strong" data-ref="job:${job.id}">${jobCode(job.id)}</button>${pill(status.label, status.tone)}</div>
        <div class="small">${escape(JOB_KIND[job.kind])} · ${job.qty} tote${job.qty > 1 ? 's' : ''}</div>
        <div class="route-line"><span>${escape(world.zones.get(job.from).name)}</span>${icon('arrowRight', 14)}<span>${escape(world.zones.get(job.to).name)}</span></div>
        <div class="small muted">${job.robotId ? `${link(`robot:${job.robotId}`, job.robotId)} · ` : ''}${left}</div>`);
    },
  };
}

// ---------------------------------------------------------------- ops table

const TABS = {
  robots: {
    head: ['Robot', 'Status', 'Task', 'Battery', 'Progress'],
    count: (table) => `${table.robots.filter((r) => r.group === 'active').length}/${table.robots.length}`,
    rows: (table) => table.robots,
    render: (r) => `
      <td><b>${escape(r.id)}</b><small>${r.kind === 'tugger' ? 'Tugger' : 'Tote AMR'}</small></td>
      <td>${pill(r.status, r.tone)}</td>
      <td class="clip">${escape(r.job ? `${r.job} · ${r.task}` : r.location)}</td>
      <td><span class="cell-bar">${bar(r.battery / 100, batteryTone(r.battery))}<small>${Math.round(r.battery)}%</small></span></td>
      <td>${r.progress === null ? '<small class="muted">–</small>' : bar(r.progress)}</td>`,
  },
  jobs: {
    head: ['Job', 'Route', 'Robot', 'Status', 'Progress'],
    count: (table) => String(table.jobs.filter((j) => j.status !== 'Done').length),
    rows: (table) => table.jobs,
    render: (j) => `
      <td><b>${j.code}</b><small>${escape(j.kindLabel)}</small></td>
      <td class="clip">${escape(j.from)} → ${escape(j.to)}</td>
      <td>${escape(j.robot ?? '–')}</td>
      <td>${pill(j.status, j.tone)}${j.late ? pill('Late', 'red') : ''}</td>
      <td>${bar(j.progress)}</td>`,
  },
  chargers: {
    head: ['Charger', 'Robot', 'Status', 'Sessions', 'Energy'],
    count: (table) => `${table.chargers.filter((c) => c.status !== 'Free').length}/${table.chargers.length}`,
    rows: (table) => table.chargers,
    render: (c) => `
      <td><b>${escape(c.name)}</b><small>${escape(c.id)}</small></td>
      <td>${c.robot ? `<span class="cell-bar">${escape(c.robot)} ${bar(c.battery / 100, batteryTone(c.battery))}</span>` : '<small class="muted">–</small>'}</td>
      <td>${pill(c.status, c.tone)}</td>
      <td>${c.sessions}</td>
      <td>${c.energyKwh.toFixed(2)} kWh</td>`,
  },
};

export function createOpsTable(elements, actions) {
  const { tabs, thead, tbody, siteLabel } = elements;
  onActivate(tabs, (ref) => actions.setTab(ref.slice(4)), '[data-ref^="tab:"]');
  onActivate(tbody, (ref) => actions.select(ref));
  let shownTab = null;
  return {
    render(view, tab, selected) {
      setHtml(tabs, Object.entries(TABS).map(([key, spec]) => `
        <button role="tab" class="tab ${key === tab ? 'on' : ''}" aria-selected="${key === tab}" data-ref="tab:${key}">${key[0].toUpperCase()}${key.slice(1)} <span>${spec.count(view.table)}</span></button>`).join(''));
      setHtml(siteLabel, `${escape(view.site.code)} · ${escape(view.site.name)}`);
      const spec = TABS[tab];
      if (shownTab !== tab) {
        tbody.innerHTML = '';
        shownTab = tab;
      }
      setHtml(thead, `<tr>${spec.head.map((label) => `<th>${label}</th>`).join('')}</tr>`);
      syncRows(tbody, spec.rows(view.table), (item) => item.ref, spec.render);
      for (const tr of tbody.children) tr.classList.toggle('selected', tr.dataset.ref === selected);
    },
  };
}

export { ROBOT_STATUS };
