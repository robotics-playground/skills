import { describe, expect, it } from 'vitest';
import { createState, createWorld, step } from '../src/sim/fleetSim.js';
import { buildSearchIndex, search } from '../src/sim/search.js';
import { deriveView, jobSteps, ROBOT_STATUS } from '../src/sim/selectors.js';

const world = createWorld();
const state = createState(world, 9);
for (let i = 0; i < 12000; i += 1) step(world, state); // 20 minutes

describe('KPIs come from the state and agree with every panel', () => {
  for (const siteId of ['A', 'B']) {
    it(`site ${siteId}: KPI values equal a fresh recomputation from raw state`, () => {
      const { kpis } = deriveView(world, state, siteId);
      const window = world.RULES.throughputWindow;
      const finished = state.jobs.filter((job) => job.site === siteId && job.status === 'done' && job.doneAt > state.t - window);
      expect(kpis.throughput).toBe(Math.round((finished.length * 3600) / Math.min(window, state.t)));
      const onTime = finished.filter((job) => job.doneAt - job.createdAt <= world.RULES.onTimeSeconds).length;
      expect(kpis.onTime).toBeCloseTo((onTime / finished.length) * 100, 1);
      const robots = state.robots.filter((robot) => robot.site === siteId);
      expect(kpis.active).toBe(robots.filter((robot) => ['toPick', 'picking', 'toDrop', 'dropping'].includes(robot.mode)).length);
      expect(kpis.charging).toBe(robots.filter((robot) => ['toCharger', 'charging'].includes(robot.mode)).length);
      expect(kpis.active + kpis.charging + kpis.idle).toBe(robots.length);
      const racks = world.ZONES.filter((zone) => zone.site === siteId && zone.kind === 'rack');
      expect(kpis.stock).toBe(racks.reduce((sum, zone) => sum + state.zones[zone.id].totes, 0));
    });

    it(`site ${siteId}: KPI cards, table rows and site switcher read the same numbers`, () => {
      const view = deriveView(world, state, siteId);
      const groups = view.table.robots.reduce((count, row) => ({ ...count, [row.group]: (count[row.group] ?? 0) + 1 }), {});
      expect(groups.active ?? 0).toBe(view.kpis.active);
      expect(groups.charging ?? 0).toBe(view.kpis.charging);
      expect(view.sites.find((site) => site.id === siteId).kpis).toBe(view.kpis);
      expect(view.table.robots.every((row) => ROBOT_STATUS[state.robots.find((robot) => robot.id === row.id).mode].label === row.status)).toBe(true);
      const charging = view.table.chargers.filter((row) => row.status === 'Charging').length;
      expect(charging).toBe(state.robots.filter((robot) => robot.site === siteId && robot.mode === 'charging').length);
    });
  }

  it('tracker steps: done steps have times, the active step follows the job status', () => {
    const open = state.jobs.find((job) => job.status === 'toDrop') ?? state.jobs.find((job) => job.status !== 'done' && job.status !== 'queued');
    const steps = jobSteps(world, state, open);
    expect(steps.map((stepInfo) => stepInfo.key)).toEqual(['assigned', 'toPick', 'picked', 'toDrop', 'done']);
    expect(steps.filter((stepInfo) => stepInfo.state === 'active')).toHaveLength(1);
    for (const stepInfo of steps.filter((candidate) => candidate.state === 'done')) expect(stepInfo.at).not.toBeNull();
    const finished = jobSteps(world, state, state.jobs.find((job) => job.status === 'done'));
    expect(finished.every((stepInfo) => stepInfo.state === 'done' && !stepInfo.eta)).toBe(true);
  });
});

describe('search', () => {
  const index = buildSearchIndex(world, state);

  it('indexes every site, robot, working zone and open job', () => {
    const refs = new Set(index.map((entry) => entry.ref));
    for (const site of world.SITES) expect(refs.has(`site:${site.id}`)).toBe(true);
    for (const robot of state.robots) expect(refs.has(`robot:${robot.id}`)).toBe(true);
    for (const zone of world.ZONES.filter((candidate) => candidate.kind !== 'home')) expect(refs.has(`zone:${zone.id}`)).toBe(true);
    for (const job of state.jobs.filter((candidate) => candidate.status !== 'done')) expect(refs.has(`job:${job.id}`)).toBe(true);
  });

  it('an exact id comes first', () => {
    expect(search(index, 'A-03')[0].ref).toBe('robot:A-03');
    expect(search(index, 'b-r7')[0].ref).toBe('zone:B-R7');
  });

  it('words and prefixes match, all tokens must match', () => {
    expect(search(index, 'charger').every((entry) => entry.words.some((word) => word.startsWith('charger')))).toBe(true);
    expect(search(index, 'pick station 2')[0].ref).toBe('zone:A-P2');
    expect(search(index, 'parts store')[0].ref).toBe('site:B');
    expect(search(index, 'tugger')[0].ref).toBe('robot:T-01');
    expect(search(index, 'zzz')).toEqual([]);
    expect(search(index, '  ')).toEqual([]);
  });

  it('finds a job by its code and by its robot', () => {
    const job = state.jobs.find((candidate) => candidate.status !== 'done' && candidate.robotId);
    const code = `J-${String(job.id).padStart(4, '0')}`;
    expect(search(index, code)[0].ref).toBe(`job:${job.id}`);
    expect(search(index, `${job.robotId} job`, 50).map((entry) => entry.ref)).toContain(`job:${job.id}`);
  });
});
