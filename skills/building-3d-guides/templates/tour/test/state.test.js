import { describe, expect, it } from 'vitest';
import { defaultViewState, formatViewState, parseViewState, TOGGLES } from '../src/state/viewState.js';
import { GRIPPER, JOINTS, PARTS, PRODUCT, SERVOS } from '../src/data/product.js';
import { forward, maxReach } from '../src/sim/kinematics.js';
import { formatValue, specRows } from '../src/ui/specRows.js';

describe('URL view state', () => {
  it('defaults give an empty query and parse back to the defaults', () => {
    expect(formatViewState(defaultViewState())).toBe('');
    expect(parseViewState('')).toEqual(defaultViewState());
  });

  it('round-trips mode, view, toggles, speed and target', () => {
    const state = { mode: 'xray', view: 'side', on: new Set(['dims', 'explode', 'power']), speed: 1.5, target: { x: 180, y: -40, z: 60 } };
    const query = formatViewState(state);
    expect(query).toBe('?mode=xray&view=side&on=power,dims,explode&speed=1.5&target=180,-40,60');
    expect(parseViewState(query)).toEqual(state);
  });

  it('every toggle survives a round trip; an empty list means all off', () => {
    const all = { ...defaultViewState(), on: new Set(TOGGLES) };
    expect(parseViewState(formatViewState(all)).on).toEqual(new Set(TOGGLES));
    const none = { ...defaultViewState(), on: new Set() };
    expect(parseViewState(formatViewState(none)).on).toEqual(new Set());
  });

  it('keeps unrelated keys and ignores bad values', () => {
    expect(formatViewState({ ...defaultViewState(), mode: 'line' }, '?low=1&mode=xray')).toBe('?low=1&mode=line');
    const parsed = parseViewState('?mode=neon&view=under&speed=9&on=power,laser&target=1,2');
    expect(parsed).toMatchObject({ mode: 'shaded', view: 'iso', speed: 2, target: null });
    expect(parsed.on).toEqual(new Set(['power']));
  });
});

describe('SPEC table', () => {
  const rows = Object.fromEntries(specRows().map((row) => [row.key, row.value]));

  it('shows the product.js values', () => {
    expect(rows.reach).toBe(formatValue(PRODUCT.reach));
    expect(rows.payload).toBe(formatValue(PRODUCT.payload));
    expect(rows.dof).toBe(`${PRODUCT.dof.value} + GRIP`);
    expect(rows.mass).toBe(`${(PRODUCT.mass.value / 1000).toFixed(2)} KG`);
    expect(rows.controller).toBe(PRODUCT.controller.value);
    JOINTS.forEach((joint) => expect(rows[`servo-${joint.id}`]).toBe(SERVOS[joint.servo].model));
    expect(rows['servo-gripper']).toBe(SERVOS[GRIPPER.servo].model);
  });

  it('product.js headline numbers agree with the model behind them', () => {
    expect(PRODUCT.reach.value).toBe(maxReach());
    expect(forward([0, 0, 0, 0]).x).toBeCloseTo(PRODUCT.reach.value, 9);
    expect(PRODUCT.dof.value).toBe(JOINTS.length);
    const total = Object.values(PARTS).reduce((sum, part) => sum + part.mass.value, 0);
    expect(PRODUCT.mass.value).toBe(Math.round(total));
  });

  it('every product value has a known source', () => {
    const sources = new Set(['datasheet', 'listing', 'estimate', 'decided']);
    for (const entry of Object.values(PRODUCT)) if (entry && typeof entry === 'object') expect(sources.has(entry.source)).toBe(true);
    for (const part of Object.values(PARTS)) expect(sources.has(part.source)).toBe(true);
  });
});
