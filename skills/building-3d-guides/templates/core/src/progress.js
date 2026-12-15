// Progress kept in this browser only (done lessons, checklists). Storage can be blocked or throw
// (private windows, sandboxed frames, even reading `window.localStorage`), so every access is guarded
// and the store keeps working in memory.

/** localStorage, or null when the browser blocks it. Never throws. */
export function safeStorage() {
  try {
    const storage = globalThis.localStorage;
    return storage ?? null;
  } catch {
    return null;
  }
}

/**
 * Store of done ids plus named checklists, saved as JSON under one key.
 * Saved shape: { done: [id, ...], lists: { listId: [itemId, ...] } }. An old plain array means `done`.
 */
export class ProgressStore {
  /** key: storage key. options.storage: object with getItem/setItem (default: localStorage, guarded). */
  constructor(key, { storage = safeStorage() } = {}) {
    this.key = key;
    this.storage = storage;
    this.done = new Set();
    this.lists = new Map();
    this.listeners = new Set();
    this.load();
  }

  load() {
    try {
      const raw = this.storage?.getItem(this.key);
      const data = raw ? JSON.parse(raw) : {};
      const done = Array.isArray(data) ? data : data.done ?? [];
      this.done = new Set(done);
      this.lists = new Map(Object.entries(Array.isArray(data) ? {} : data.lists ?? {}).map(([id, items]) => [id, new Set(items)]));
    } catch {
      this.done = new Set();
      this.lists = new Map();
    }
  }

  save() {
    const data = { done: [...this.done], lists: Object.fromEntries([...this.lists].map(([id, items]) => [id, [...items]])) };
    try {
      this.storage?.setItem(this.key, JSON.stringify(data));
    } catch {
      // Progress stays for this page view only.
    }
    for (const listener of this.listeners) listener(this);
  }

  /** listener(store) after every change. Returns an unsubscribe function. */
  onChange(listener) {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  has(id) { return this.done.has(id); }

  set(id, on) {
    if (on === this.done.has(id)) return;
    if (on) this.done.add(id); else this.done.delete(id);
    this.save();
  }

  toggle(id) {
    this.set(id, !this.done.has(id));
    return this.done.has(id);
  }

  /** How many of `ids` are done (all done ids when omitted). */
  count(ids) {
    return ids ? ids.filter((id) => this.done.has(id)).length : this.done.size;
  }

  /** Checklist `listId`: { has(item), set(item, on), toggle(item), items(), count() }. Items are strings or numbers. */
  checklist(listId) {
    const items = () => {
      if (!this.lists.has(listId)) this.lists.set(listId, new Set());
      return this.lists.get(listId);
    };
    const key = (item) => String(item);
    return {
      has: (item) => items().has(key(item)),
      set: (item, on) => {
        if (on === items().has(key(item))) return;
        if (on) items().add(key(item)); else items().delete(key(item));
        this.save();
      },
      toggle: (item) => {
        const on = !items().has(key(item));
        if (on) items().add(key(item)); else items().delete(key(item));
        this.save();
        return on;
      },
      items: () => [...items()],
      count: () => items().size,
    };
  }

  /** Forget everything. */
  clear() {
    this.done.clear();
    this.lists.clear();
    this.save();
  }
}
