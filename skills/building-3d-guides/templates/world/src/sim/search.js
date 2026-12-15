// Search over sites, zones, robots and jobs. Pure: build the index from the world + state, then query it.
import { JOB_KIND, jobCode } from './selectors.js';

/**
 * @typedef {object} SearchEntry
 * @property {string} ref     selection key: 'site:A', 'zone:A-R1', 'robot:A-01', 'job:42'
 * @property {string} kind    'site' | 'zone' | 'robot' | 'job'
 * @property {string} title   main text (id or name)
 * @property {string} subtitle
 * @property {string} site
 * @property {string[]} words lower-case words that match
 */

// Words of the texts; hyphenated ids count whole ("a-03") and in parts ("a", "03").
const words = (...texts) => {
  const whole = texts.filter(Boolean).join(' ').toLowerCase().split(/[\s·,/()→+]+/).filter(Boolean);
  return [...new Set([...whole, ...whole.flatMap((word) => (word.includes('-') ? word.split('-').filter(Boolean) : []))])];
};

/** Build the search index. Jobs: every open job plus the last `recentJobs` finished ones. */
export function buildSearchIndex(world, state, { recentJobs = 40 } = {}) {
  /** @type {SearchEntry[]} */
  const entries = [];
  for (const site of world.SITES) {
    entries.push({ ref: `site:${site.id}`, kind: 'site', title: site.name, subtitle: `${site.code} · ${site.kind}`, site: site.id, words: words(site.name, site.code, site.kind, 'site') });
  }
  for (const zone of world.ZONES) {
    if (zone.kind === 'home') continue;
    const site = world.SITES.find((candidate) => candidate.id === zone.site);
    entries.push({ ref: `zone:${zone.id}`, kind: 'zone', title: zone.name, subtitle: `${zone.id} · ${zone.kind} · ${site.code}`, site: zone.site, words: words(zone.name, zone.id, zone.kind) });
  }
  for (const robot of state.robots) {
    const spec = world.ROBOTS.find((candidate) => candidate.id === robot.id);
    entries.push({ ref: `robot:${robot.id}`, kind: 'robot', title: robot.id, subtitle: spec.model, site: robot.site, words: words(robot.id, spec.model, robot.kind, 'robot') });
  }
  const done = state.jobs.filter((job) => job.status === 'done').slice(-recentJobs);
  for (const job of [...state.jobs.filter((candidate) => candidate.status !== 'done'), ...done]) {
    const from = world.zones.get(job.from).name;
    const to = world.zones.get(job.to).name;
    const code = jobCode(job.id);
    entries.push({ ref: `job:${job.id}`, kind: 'job', title: code, subtitle: `${JOB_KIND[job.kind]} · ${from} → ${to}`, site: job.site, words: words(code, String(job.id), JOB_KIND[job.kind], from, to, job.robotId, 'job') });
  }
  return entries;
}

function score(entry, token) {
  const title = entry.title.toLowerCase();
  if (title === token) return 100;
  if (entry.words.some((word) => word === token)) return 60;
  if (title.startsWith(token)) return 50;
  if (entry.words.some((word) => word.startsWith(token))) return 30;
  if (title.includes(token)) return 15;
  return 0;
}

const KIND_ORDER = { robot: 0, zone: 1, site: 2, job: 3 };

/** Entries matching every token of `query`, best first (score, then kind, then title). */
export function search(index, query, limit = 8) {
  const tokens = query.toLowerCase().split(/\s+/).filter(Boolean);
  if (!tokens.length) return [];
  const found = [];
  for (const entry of index) {
    let total = 0;
    for (const token of tokens) {
      const value = score(entry, token);
      if (!value) {
        total = 0;
        break;
      }
      total += value;
    }
    if (total) found.push({ entry, total });
  }
  found.sort((a, b) => b.total - a.total || KIND_ORDER[a.entry.kind] - KIND_ORDER[b.entry.kind] || a.entry.title.localeCompare(b.entry.title));
  return found.slice(0, limit).map((item) => item.entry);
}
