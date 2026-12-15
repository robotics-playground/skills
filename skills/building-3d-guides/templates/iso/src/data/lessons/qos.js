import { compose, span } from '../helpers.js';
import { simulateQueue } from '../models.js';

const code = `
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from std_msgs.msg import String


class SlowListener(Node):
    def __init__(self):
        super().__init__('slow_listener')
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, 'chatter', self.on_msg, qos)

    def on_msg(self, msg):
        time.sleep(0.25)  # slow work: 4 messages per second
        self.get_logger().info(f'done with {msg.data}')

# The talker publishes on chatter every 0.1 s (10 Hz).
`;

/** Talker rate, callback rate and queue depth of this lesson. */
export const QOS = { publishHz: 10, takeHz: 4, depth: 5 };

const NODE = [2.4, 2.4, 1.5];
const DIAG = [0.8, -0.8];
const FRONT = [7.4, -5.0];
const base = {
  nodes: [
    { id: 'talker', at: [0, 0], size: NODE, text: 'talker', caption: '10 Hz' },
    { id: 'listener', at: [8.6, -8.6], size: NODE, text: 'listener', caption: '0.25 s per msg' },
    { id: 'bin', at: [5.6, 0.4], size: [3.6, 2.0, 0.18], flat: true, tone: 'warn', text: '' },
  ],
  edges: [{ id: 'chatter', from: 'talker', to: 'listener', offset: -1.7, text: '/chatter' }],
  chips: [{ id: 'bin-label', at: [9.2, 2.4, 0], text: 'dropped', tone: 'warn', dy: 14 }],
};

const msg = (n) => `m${n}`;

/** Scene and live rows for the queue state after `seconds`, both from one simulation run. */
function snapshot(seconds, { highlightDrops = false, hideDrops = false } = {}) {
  const sim = simulateQueue({ ...QOS, seconds });
  // queue[0] is the oldest message: it sits in slot 0, next to the listener.
  const items = sim.queue.map((n) => ({ id: msg(n), tone: 'active' }));
  const dropped = sim.droppedIds.map((n, i) => ({
    id: msg(n), at: [6.15 + (i % 4) * 0.85, 0.95 + Math.floor(i / 4) * 0.95, 0.18], tone: 'warn', hatch: true,
    ghost: hideDrops,
  }));
  const working = sim.working ? [{ id: msg(sim.working), onNode: 'listener', tone: 'ok' }] : [];
  const scene = compose(base, {
    queues: [{ id: 'queue', at: FRONT, dir: [-DIAG[0], -DIAG[1]], slots: QOS.depth, items, text: `queue · depth ${QOS.depth}` }],
    tokens: [...working, ...dropped],
    highlight: [],
  });
  const rows = [
    { id: 'published', label: 'Published', sub: `${seconds} s × ${QOS.publishHz} Hz`, value: sim.published },
    { id: 'taken', label: 'Taken by callback', value: sim.taken },
    { id: 'waiting', label: 'Waiting', sub: 'oldest first', chips: sim.queue.map((n) => `#${n}`) },
    { id: 'dropped', label: 'Dropped', value: hideDrops ? '?' : sim.dropped, tone: highlightDrops ? 'warn' : undefined },
  ];
  return { sim, scene, rows };
}

const half = snapshot(0.5);
const one = snapshot(1);
const twoQuestion = snapshot(2, { hideDrops: true });
const two = snapshot(2, { highlightDrops: true });

const steps = [
  {
    id: 'queue',
    title: 'Every subscription has a queue',
    kind: 'CONCEPT',
    text: [
      'Messages that arrive while the callback is busy wait in a queue. Its size is the history depth.',
      'The number 10 in create_subscription(..., 10) is this depth. It also means KEEP_LAST history and RELIABLE delivery.',
    ],
    lines: [span(code, 'qos = QoSProfile', ')'), span(code, 'create_subscription')],
    scene: compose(snapshot(0).scene, { highlight: ['listener'] }),
    state: { title: 'Subscription QoS', rows: [
      { label: 'History', value: 'KEEP_LAST' },
      { label: 'Depth', value: QOS.depth, tone: 'active' },
      { label: 'Reliability', value: 'RELIABLE' },
    ] },
  },
  {
    id: 'slow',
    title: 'A fast talker, a slow listener',
    kind: 'STEP',
    text: [
      `The talker sends ${QOS.publishHz} messages per second. The callback needs 0.25 s per message, so it takes only ${QOS.takeHz} per second.`,
      `After 0.5 s: ${half.sim.published} sent, ${half.sim.taken} taken, ${half.sim.queue.length} waiting. The queue grows.`,
    ],
    lines: [span(code, 'def on_msg', 'time.sleep')],
    sim: { ...QOS, seconds: 0.5 },
    scene: half.scene,
    state: { title: 'After 0.5 s', rows: half.rows },
  },
  {
    id: 'full',
    title: 'The queue is full',
    kind: 'STEP',
    text: [
      `After 1 s: ${one.sim.published} sent, ${one.sim.taken} taken. Only ${QOS.depth} fit in the queue.`,
      `With KEEP_LAST, a new message at a full queue pushes out the oldest waiting one. ${one.sim.dropped} message is gone already.`,
    ],
    lines: [span(code, 'history=HistoryPolicy.KEEP_LAST', 'depth=5')],
    sim: { ...QOS, seconds: 1 },
    scene: one.scene,
    state: { title: 'After 1 s', rows: one.rows },
  },
  {
    id: 'count',
    title: 'Count the losses',
    kind: 'PROBLEM',
    text: [
      `After 2 s the talker has sent ${two.sim.published} messages. The callback has taken ${two.sim.taken}. The queue holds ${QOS.depth}.`,
      'How many messages were dropped? Work it out, then go to the next step.',
    ],
    lines: [span(code, 'depth=5'), span(code, 'time.sleep')],
    sim: { ...QOS, seconds: 2 },
    scene: twoQuestion.scene,
    state: { title: 'After 2 s', rows: twoQuestion.rows },
  },
  {
    id: 'answer',
    title: `${two.sim.dropped} messages dropped`,
    kind: 'STEP',
    text: [
      `${two.sim.published} sent − ${two.sim.taken} taken − ${QOS.depth} waiting = ${two.sim.dropped} dropped. The listener never sees them.`,
      'The listener always works on fairly new data, but it skips messages. For sensor streams that is often what you want.',
    ],
    lines: [span(code, 'history=HistoryPolicy.KEEP_LAST', 'depth=5')],
    sim: { ...QOS, seconds: 2 },
    scene: two.scene,
    state: { title: 'After 2 s', rows: two.rows },
  },
  {
    id: 'reliable',
    title: 'RELIABLE is not a bigger queue',
    kind: 'CONCEPT',
    text: [
      'RELIABLE makes the middleware resend packets that the network lost. It does not keep more messages: the queue is still depth 5.',
      'To lose fewer, make the callback faster, raise the depth, or use KEEP_ALL. For sensors, qos_profile_sensor_data (BEST_EFFORT, depth 5) keeps only fresh data.',
    ],
    notice: 'QoS must be compatible: a RELIABLE subscription does not connect to a BEST_EFFORT publisher. ros2 topic info -v shows the QoS of each end.',
    lines: [span(code, 'reliability=ReliabilityPolicy.RELIABLE')],
    sim: { ...QOS, seconds: 2 },
    scene: compose(two.scene, { highlight: ['chatter'] }),
    state: { title: 'Policies', rows: [
      { label: 'RELIABLE', sub: 'resend lost packets', value: 'network' },
      { label: 'KEEP_LAST 5', sub: 'drop oldest when full', value: 'queue', tone: 'active' },
      { label: 'KEEP_ALL', sub: 'keep all, up to limits', value: 'queue' },
    ] },
  },
];

export const qos = {
  id: 'qos',
  title: 'Queue Depth and QoS',
  summary: 'History depth, KEEP_LAST and RELIABLE: why a slow subscriber loses messages.',
  code: { file: 'slow_listener.py', text: code },
  icon: compose(one.scene, { remove: ['bin', 'bin-label', 'chatter', ...one.sim.droppedIds.map(msg)] }),
  steps,
};
