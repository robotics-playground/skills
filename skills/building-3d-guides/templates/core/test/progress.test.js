import { describe, expect, it } from 'vitest';
import { ProgressStore, safeStorage } from '../src/progress.js';

function memoryStorage(initial = {}) {
  const data = { ...initial };
  return { data, getItem: (key) => data[key] ?? null, setItem: (key, value) => { data[key] = String(value); } };
}

const throwing = {
  getItem() { throw new Error('SecurityError'); },
  setItem() { throw new Error('QuotaExceededError'); },
};

describe('ProgressStore', () => {
  it('saves done ids and checklists as JSON and loads them back', () => {
    const storage = memoryStorage();
    const store = new ProgressStore('k', { storage });
    store.set('board', true);
    store.checklist('steps:board').set(2, true);
    const again = new ProgressStore('k', { storage });
    expect(again.has('board')).toBe(true);
    expect(again.checklist('steps:board').has(2)).toBe(true);
    expect(again.checklist('steps:board').count()).toBe(1);
    expect(JSON.parse(storage.data.k)).toEqual({ done: ['board'], lists: { 'steps:board': ['2'] } });
  });

  it('reads the old format (a plain array of done ids)', () => {
    const store = new ProgressStore('k', { storage: memoryStorage({ k: '["system","board"]' }) });
    expect(store.count(['system', 'board', 'machine'])).toBe(2);
  });

  it('keeps working in memory when storage throws on read and write', () => {
    const store = new ProgressStore('k', { storage: throwing });
    expect(store.has('x')).toBe(false);
    expect(store.toggle('x')).toBe(true);
    expect(store.has('x')).toBe(true);
    expect(store.checklist('c').toggle('a')).toBe(true);
  });

  it('starts empty on corrupt JSON and without storage', () => {
    expect(new ProgressStore('k', { storage: memoryStorage({ k: '{oops' }) }).count()).toBe(0);
    const store = new ProgressStore('k', { storage: null });
    store.set('a', true);
    expect(store.has('a')).toBe(true);
  });

  it('notifies listeners on change and clears', () => {
    const store = new ProgressStore('k', { storage: memoryStorage() });
    let calls = 0;
    store.onChange(() => { calls += 1; });
    store.toggle('a');
    store.set('a', true); // no change, no call
    store.clear();
    expect(calls).toBe(2);
    expect(store.count()).toBe(0);
  });

  it('safeStorage never throws when the localStorage getter throws', () => {
    const descriptor = Object.getOwnPropertyDescriptor(globalThis, 'localStorage');
    Object.defineProperty(globalThis, 'localStorage', { configurable: true, get() { throw new Error('blocked'); } });
    try {
      expect(safeStorage()).toBeNull();
    } finally {
      if (descriptor) Object.defineProperty(globalThis, 'localStorage', descriptor); else delete globalThis.localStorage;
    }
  });
});
