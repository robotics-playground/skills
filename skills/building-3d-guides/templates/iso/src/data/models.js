// Small pure models behind the lessons. Panels and diagrams both read these results, so a number is
// computed once.

/**
 * A publisher sends at `publishHz` (first message at 1/publishHz s). One subscription with a KEEP_LAST queue of
 * `depth` feeds a callback that takes 1/takeHz s per message and starts as soon as it is free and a message waits.
 * When a message arrives at a full queue, the oldest waiting message is dropped.
 * At equal times: a finished callback takes the next message first, then the new message arrives.
 * Returns the state at `seconds`: { published, taken, dropped, queue: [ids], droppedIds: [ids], working: id | null }.
 * Message ids count from 1. `keepAll: true` never drops (KEEP_ALL).
 */
export function simulateQueue({ publishHz, takeHz, depth, seconds, keepAll = false }) {
  // Integer time: one tick is 1 / (publishHz · takeHz) s, so every event time is a whole number.
  const publishEvery = takeHz;
  const workTicks = publishHz;
  const end = Math.round(seconds * publishHz * takeHz);
  const queue = [];
  const droppedIds = [];
  let published = 0;
  let taken = 0;
  let busyUntil = -1;
  let working = null;
  const takeIfFree = (now) => {
    if (busyUntil <= now && queue.length) {
      working = queue.shift();
      taken += 1;
      busyUntil = now + workTicks;
    } else if (busyUntil <= now) {
      working = null;
    }
  };
  for (let now = 1; now <= end; now += 1) {
    takeIfFree(now);
    if (now % publishEvery === 0) {
      published += 1;
      if (!keepAll && queue.length >= depth) droppedIds.push(queue.shift());
      queue.push(published);
      takeIfFree(now);
    }
  }
  return { published, taken, dropped: droppedIds.length, queue: [...queue], droppedIds, working };
}

/**
 * Executor timeline in whole milliseconds. Sources:
 *   timers: [{ id, period, duration, group }]   first call at `period`, like an rclpy timer;
 *   events: [{ id, at, duration, group }]        one message arriving at `at`.
 * groups: { name: 'exclusive' | 'reentrant' }. threads: worker count.
 * A ready source waits until a thread is free and, for an exclusive group, no other callback of its group runs.
 * Timers do not queue missed periods: when a late timer runs, its next call is the next period after now.
 * Returns runs [{ id, source, start, end, thread, due, late }] sorted by start.
 */
export function scheduleCallbacks({ threads = 1, horizon = 500, timers = [], events = [], groups = {} }) {
  const runs = [];
  const busy = Array.from({ length: threads }, () => ({ until: 0, group: null }));
  const timerState = timers.map((timer) => ({ ...timer, next: timer.period }));
  const pending = events.map((event) => ({ ...event, done: false }));
  const groupBusy = (group, now) => busy.some((worker) => worker.until > now && worker.group === group);
  const canStart = (group, now) => groups[group] === 'reentrant' || !groupBusy(group, now);

  for (let now = 0; now <= horizon; now += 1) {
    // Ready work in rclpy's order: timers first, then subscriptions; older first.
    const ready = [
      ...timerState.filter((timer) => timer.next <= now).map((timer) => ({ kind: 'timer', ref: timer, due: timer.next })),
      ...pending.filter((event) => !event.done && event.at <= now).map((event) => ({ kind: 'event', ref: event, due: event.at })),
    ];
    for (const item of ready) {
      const worker = busy.findIndex((slot) => slot.until <= now);
      if (worker < 0) break;
      const { ref } = item;
      if (!canStart(ref.group, now)) continue;
      busy[worker] = { until: now + ref.duration, group: ref.group };
      runs.push({ id: `${ref.id}@${item.due}`, source: ref.id, start: now, end: now + ref.duration, thread: worker, due: item.due, late: now - item.due });
      if (item.kind === 'timer') ref.next = (Math.floor(now / ref.period) + 1) * ref.period;
      else ref.done = true;
    }
  }
  return runs.sort((a, b) => a.start - b.start || a.thread - b.thread);
}

/** Translation of `frame` in `root` by walking parent links and adding offsets (no rotations). */
export function composeChain(frames, frame, root) {
  const chain = [frame];
  const total = [0, 0, 0];
  let current = frame;
  while (current !== root) {
    const entry = frames[current];
    if (!entry || !entry.parent) throw new Error(`no path from ${frame} to ${root}`);
    entry.offset.forEach((value, axis) => { total[axis] += value; });
    current = entry.parent;
    chain.push(current);
  }
  return { chain, translation: total.map((value) => Math.round(value * 100) / 100) };
}

/** Fibonacci feedback and result as the action server in the actions lesson computes them. */
export function fibonacciRun(order) {
  const sequence = [0, 1];
  const feedback = [];
  for (let i = 1; i < order; i += 1) {
    sequence.push(sequence[i] + sequence[i - 1]);
    feedback.push([...sequence]);
  }
  return { feedback, result: sequence };
}
