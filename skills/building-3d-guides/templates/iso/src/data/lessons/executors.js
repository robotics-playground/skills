import { compose, span } from '../helpers.js';
import { scheduleCallbacks } from '../models.js';

const code = `
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from std_msgs.msg import String


class Robot(Node):
    def __init__(self):
        super().__init__('robot')
        fast = MutuallyExclusiveCallbackGroup()
        slow = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.1, self.control, callback_group=fast)
        self.create_subscription(
            String, 'plan_request', self.plan, 10, callback_group=slow)

    def control(self):
        pass  # about 20 ms of work, every 100 ms

    def plan(self, msg):
        time.sleep(0.25)  # 250 ms of slow work


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(Robot())
    executor.spin()
`;

const MS = 50; // milliseconds per grid unit along x
const HORIZON = 450;
const LANE = 2.3;
const control = { id: 'control', period: 100, duration: 20 };
const plan = { id: 'plan', at: 120, duration: 250 };

/** Executor runs for one setup; same function the state rows read. */
export function executorRuns({ threads, sameGroup }) {
  return scheduleCallbacks({
    threads,
    horizon: HORIZON,
    timers: [{ ...control, group: sameGroup ? 'default' : 'fast' }],
    events: [{ ...plan, group: sameGroup ? 'default' : 'slow' }],
    groups: { default: 'exclusive', fast: 'exclusive', slow: 'exclusive' },
  });
}

const dues = [];
for (let t = control.period; t < HORIZON; t += control.period) dues.push(t);

function summary(runs) {
  const controlRuns = runs.filter((run) => run.source === 'control');
  const ran = new Set(controlRuns.map((run) => run.due));
  const lastStart = Math.max(...controlRuns.map((run) => run.start));
  return {
    starts: controlRuns.map((run) => `${run.start}`),
    worst: Math.max(...controlRuns.map((run) => run.late)),
    skipped: dues.filter((due) => !ran.has(due) && due < lastStart),
  };
}

function timeline(runs, { threads, markLate = false, highlight = [] }) {
  const nodes = [];
  for (let lane = 0; lane < threads; lane += 1) {
    nodes.push({ id: `lane${lane}`, at: [-0.4, lane * LANE, 0], size: [HORIZON / MS + 0.8, 1.7, 0.12], flat: true, text: '' });
  }
  for (const run of runs) {
    const late = markLate && run.late > 0;
    nodes.push({
      id: run.id, at: [run.start / MS, run.thread * LANE + 0.25, 0.12], size: [Math.max(0.42, (run.end - run.start) / MS), 1.2, run.source === 'plan' ? 0.9 : 0.6],
      text: run.source === 'plan' ? 'plan()' : '', tone: late ? 'warn' : run.source === 'plan' ? 'ink' : 'idle', hatch: late,
      badge: late ? `+${run.late} ms` : undefined, badgeTone: 'warn', ring: false,
    });
  }
  // Due markers and the time axis sit in front of the lanes (bigger y is nearer the viewer).
  const front = (threads - 1) * LANE + 2.1;
  const tokens = [
    ...dues.map((due) => ({ id: `due${due}`, at: [due / MS, front, 0], size: 0.4, tone: 'idle' })),
    { id: 'msg', at: [plan.at / MS, front, 0], size: 0.4, tone: 'ink' },
  ];
  const chips = [
    ...[0, 100, 200, 300, 400].map((t) => ({ id: `tick${t}`, at: [t / MS, front + 0.6, 0], text: `${t} ms`, dx: -22, dy: 14 })),
    ...Array.from({ length: threads }, (_, lane) => ({ id: `lane${lane}-name`, at: [-0.4, lane * LANE + 1.7, 0], text: `thread ${lane + 1}`, dx: -38, dy: 4, tone: 'ink' })),
  ];
  return { nodes, tokens, chips, highlight };
}

const single = executorRuns({ threads: 1, sameGroup: true });
const oneGroup = executorRuns({ threads: 2, sameGroup: true });
const twoGroups = executorRuns({ threads: 2, sameGroup: false });
const s1 = summary(single);
const s2 = summary(oneGroup);
const s3 = summary(twoGroups);

const rows = (s, threads) => [
  { label: 'Threads', value: threads },
  { label: 'control() starts', sub: 'ms', chips: s.starts },
  { label: 'Worst delay', value: `${s.worst} ms`, tone: s.worst > 0 ? 'warn' : 'active' },
  { label: 'Skipped calls', value: s.skipped.length },
];

const steps = [
  {
    id: 'spin',
    title: 'spin() waits, then runs callbacks',
    kind: 'CONCEPT',
    text: [
      'An executor waits for work: a timer that is due, a message, a service request. Then it runs the matching callback.',
      'Here a timer wants control() every 100 ms, and a message at 120 ms asks for plan(), which takes 250 ms.',
    ],
    lines: [span(code, 'self.create_timer'), span(code, 'self.create_subscription', "'plan_request'")],
    scene: compose(timeline([], { threads: 1 }), { highlight: ['msg', ...dues.map((due) => `due${due}`)] }),
    state: { title: 'Work', rows: [
      { label: 'control()', sub: 'timer', value: 'every 100 ms, 20 ms' },
      { label: 'plan()', sub: 'subscription', value: 'at 120 ms, 250 ms' },
    ] },
  },
  {
    id: 'single',
    title: 'One thread, one callback at a time',
    kind: 'STEP',
    text: [
      'rclpy.spin(node) uses a SingleThreadedExecutor. It runs one callback, then the next.',
      'plan() starts at 120 ms and holds the only thread until 370 ms. Nothing else runs meanwhile.',
    ],
    lines: [span(code, 'def plan', 'time.sleep')],
    scene: timeline(single, { threads: 1, highlight: ['plan@120'] }),
    state: { title: 'Single thread', rows: rows(s1, 1) },
  },
  {
    id: 'late',
    title: 'The timer runs late',
    kind: 'STEP',
    text: [
      `control() was due at 200 ms but starts at ${s1.starts[1]} ms: ${s1.worst} ms late.`,
      `A late timer does not catch up. The call due at ${s1.skipped.join(', ')} ms is skipped; the next one is on time again.`,
    ],
    lines: [span(code, 'def control', 'pass')],
    scene: timeline(single, { threads: 1, markLate: true }),
    state: { title: 'Single thread', rows: rows(s1, 1) },
  },
  {
    id: 'one-group',
    title: 'Two threads, one group',
    kind: 'STEP',
    text: [
      'A MultiThreadedExecutor has more threads. But every node starts with one default callback group, and it is mutually exclusive.',
      'Callbacks in a mutually exclusive group never overlap. So thread 2 sits idle and control() is still late.',
    ],
    notice: 'More threads alone do not help. Put callbacks that may overlap in different groups.',
    lines: [span(code, 'executor = MultiThreadedExecutor', 'executor.spin()')],
    scene: timeline(oneGroup, { threads: 2, markLate: true }),
    state: { title: 'Two threads, default group', rows: rows(s2, 2) },
  },
  {
    id: 'two-groups',
    title: 'Two groups: no waiting',
    kind: 'STEP',
    text: [
      'Give control() and plan() their own groups. Now the executor may run them at the same time on two threads.',
      `control() starts at ${s3.starts.join(', ')} ms: worst delay ${s3.worst} ms.`,
    ],
    lines: [span(code, 'fast = Mutually', "String, 'plan_request'")],
    scene: timeline(twoGroups, { threads: 2, markLate: true, highlight: twoGroups.filter((run) => run.source === 'control').map((run) => run.id) }),
    state: { title: 'Two threads, two groups', rows: rows(s3, 2) },
  },
  {
    id: 'gil',
    title: 'Threads in Python',
    kind: 'CONCEPT',
    text: [
      'Python runs one thread of Python code at a time (the GIL). Threads still help a lot when a callback waits: sleep, I/O, a service call.',
      'A ReentrantCallbackGroup lets the same callback overlap with itself, for example two plan requests at once.',
    ],
    notice: 'Shared data between groups needs care: two callbacks can now change it at the same time.',
    lines: [span(code, 'fast = Mutually', 'slow = Mutually')],
    scene: timeline(twoGroups, { threads: 2, highlight: ['plan@120'] }),
    state: { title: 'Two threads, two groups', rows: rows(s3, 2) },
  },
];

export const executors = {
  id: 'executors',
  title: 'Executors',
  summary: 'Single- and multi-threaded executors, callback groups, and why a timer runs late.',
  code: { file: 'executors.py', text: code },
  icon: { nodes: [
    { id: 'a', at: [0, 0, 0], size: [3, 1, 0.5], tone: 'ink' },
    { id: 'b', at: [3.3, 0, 0], size: [0.6, 1, 0.5], tone: 'warn', hatch: true },
    { id: 'c', at: [0.6, 1.5, 0], size: [0.6, 1, 0.5] },
    { id: 'd', at: [2.6, 1.5, 0], size: [0.6, 1, 0.5] },
  ] },
  steps,
};
