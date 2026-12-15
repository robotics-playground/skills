import { GUIDE } from '../data/guide.js';

const STORAGE_KEY = GUIDE.storageKey;

/** Lessons marked done, kept in this browser only. Storage can be blocked, so every access is guarded. */
export class Progress {
  constructor() {
    this.done = new Set();
    try {
      this.done = new Set(JSON.parse(localStorage.getItem(STORAGE_KEY) ?? '[]'));
    } catch {
      this.done = new Set();
    }
  }

  has(lessonId) {
    return this.done.has(lessonId);
  }

  toggle(lessonId) {
    if (this.done.has(lessonId)) this.done.delete(lessonId); else this.done.add(lessonId);
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify([...this.done]));
    } catch {
      // Progress stays for this page view only.
    }
  }
}
