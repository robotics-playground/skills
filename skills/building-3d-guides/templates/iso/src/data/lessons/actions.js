import { compose, span } from '../helpers.js';
import { fibonacciRun } from '../models.js';

const code = `
import time
from rclpy.node import Node
from rclpy.action import ActionClient, ActionServer, CancelResponse
from action_tutorials_interfaces.action import Fibonacci


class FibServer(Node):
    def __init__(self):
        super().__init__('fib_server')
        self.server = ActionServer(
            self, Fibonacci, 'fibonacci', self.execute,
            cancel_callback=lambda request: CancelResponse.ACCEPT)

    def execute(self, goal_handle):
        seq = [0, 1]
        feedback = Fibonacci.Feedback()
        for i in range(1, goal_handle.request.order):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return Fibonacci.Result()
            seq.append(seq[i] + seq[i - 1])
            feedback.partial_sequence = seq
            goal_handle.publish_feedback(feedback)
            time.sleep(1.0)
        goal_handle.succeed()
        return Fibonacci.Result(sequence=seq)


# client = ActionClient(node, Fibonacci, 'fibonacci')
# sent = client.send_goal_async(Fibonacci.Goal(order=5),
#                               feedback_callback=on_feedback)
# goal_handle = sent.result()          # .accepted is True
# result = goal_handle.get_result_async()
# goal_handle.cancel_goal_async()      # to stop early
`;

const ORDER = 5;
const run = fibonacciRun(ORDER);
const list = (values) => `[${values.join(', ')}]`;

const NODE = [3.6, 3.6, 1.5];
const base = {
  nodes: [
    { id: 'client', at: [0, 0], size: NODE, text: 'client', caption: 'action client' },
    { id: 'server', at: [7.6, -7.6], size: NODE, text: 'fib_server', caption: 'action server' },
  ],
  edges: [
    { id: 'cancel', from: 'client', to: 'server', offset: -1.35, text: 'cancel', dashed: true, ghost: true, labelAt: 0.16, labelDy: 0 },
    { id: 'goal', from: 'client', to: 'server', offset: -0.45, text: 'goal', labelAt: 0.16, labelDy: 0 },
    { id: 'feedback', from: 'server', to: 'client', offset: -0.45, text: 'feedback', labelAt: 0.84, labelDy: 0 },
    { id: 'result', from: 'server', to: 'client', offset: -1.35, text: 'result', labelAt: 0.84, labelDy: 0 },
  ],
};
const quiet = { goal: { ghost: true }, feedback: { ghost: true }, result: { ghost: true } };

const steps = [
  {
    id: 'channels',
    title: 'A long task with updates',
    kind: 'CONCEPT',
    text: [
      'An action is for work that takes time: move an arm, drive to a pose. The client sends a goal, gets feedback while it runs, then one result.',
      'Under the hood an action is three services (goal, cancel, result) and two topics (feedback, status).',
    ],
    lines: [span(code, 'self.server = ActionServer', 'cancel_callback')],
    scene: compose(base, { patch: { ...quiet, cancel: { ghost: true } }, highlight: ['server'] }),
    state: { title: 'Action /fibonacci', rows: [
      { label: 'goal', sub: 'service', value: 'int32 order' },
      { label: 'feedback', sub: 'topic', value: 'int32[] partial_sequence' },
      { label: 'result', sub: 'service', value: 'int32[] sequence' },
      { label: 'cancel · status', sub: 'service · topic', value: 'built in' },
    ] },
  },
  {
    id: 'goal',
    title: 'Send a goal',
    kind: 'STEP',
    text: [
      `send_goal_async() sends Goal(order=${ORDER}). The server accepts or rejects it; the future gives a goal handle.`,
      'After it is accepted, the server runs execute() for this goal.',
    ],
    lines: [span(code, '# sent = client.send_goal_async', '# goal_handle = sent.result()')],
    scene: compose(base, { patch: { feedback: { ghost: true }, result: { ghost: true } }, tokens: [{ id: 'g', on: 'goal', t: 0.6 }], highlight: ['goal', 'g'] }),
    state: { title: 'Goal', rows: [
      { label: 'order', value: ORDER },
      { label: 'Accepted', value: 'yes', tone: 'active' },
      { label: 'Status', value: 'EXECUTING' },
    ] },
  },
  {
    id: 'feedback',
    title: 'Feedback streams back',
    kind: 'STEP',
    text: [
      'Each loop adds one number and publishes the sequence so far as feedback. The client gets it in feedback_callback.',
      'Feedback is a topic: many small updates, no reply.',
    ],
    lines: [span(code, 'for i in range', 'time.sleep')],
    scene: compose(base, {
      patch: { result: { ghost: true } },
      tokens: [
        { id: 'g', onNode: 'server', tone: 'ok' },
        { id: 'f1', on: 'feedback', t: 0.78 },
        { id: 'f2', on: 'feedback', t: 0.5 },
        { id: 'f3', on: 'feedback', t: 0.22 },
      ],
      highlight: ['feedback', 'server'],
    }),
    state: { title: 'Feedback so far', rows: run.feedback.slice(0, 3).map((values, i) => ({
      label: `#${i + 1}`, sub: 'partial_sequence', value: list(values), tone: i === 2 ? 'active' : undefined,
    })) },
  },
  {
    id: 'result',
    title: 'The result arrives',
    kind: 'STEP',
    text: [
      'When the loop ends, the server calls succeed() and returns the result. The status becomes SUCCEEDED.',
      'The client asked for it with get_result_async(); that future is now done.',
    ],
    lines: [span(code, 'goal_handle.succeed()', 'return Fibonacci.Result(sequence'), span(code, '# result = goal_handle')],
    scene: compose(base, { tokens: [{ id: 'g', on: 'result', t: 0.7, tone: 'ok' }], highlight: ['result', 'client'] }),
    state: { title: 'Result', rows: [
      { label: 'sequence', value: list(run.result), tone: 'active' },
      { label: 'Feedback messages', value: run.feedback.length },
      { label: 'Status', value: 'SUCCEEDED' },
    ] },
  },
  {
    id: 'cancel',
    title: 'Stop it on the way',
    kind: 'STEP',
    text: [
      'cancel_goal_async() asks the server to stop. This server accepts cancel requests; by default rclpy rejects them.',
      'execute() checks is_cancel_requested on each loop, calls canceled() and returns early. The status becomes CANCELED.',
    ],
    notice: 'Cancel requests are callbacks too. If execute() blocks the only thread, the cancel waits until it ends. Use a MultiThreadedExecutor (see Executors).',
    lines: [span(code, 'cancel_callback'), span(code, 'if goal_handle.is_cancel_requested', 'return Fibonacci.Result()'), span(code, '# goal_handle.cancel_goal_async')],
    scene: compose(base, {
      patch: { cancel: { ghost: false, dashed: false }, result: { ghost: true } },
      tokens: [{ id: 'g', onNode: 'server', tone: 'warn' }, { id: 'c', on: 'cancel', t: 0.62, tone: 'warn' }],
      highlight: ['cancel'],
    }),
    state: { title: 'Goal', rows: [
      { label: 'Last feedback', value: list(run.feedback[1]) },
      { label: 'Cancel', value: 'accepted', tone: 'warn' },
      { label: 'Status', value: 'CANCELED' },
    ] },
  },
];

export const actions = {
  id: 'actions',
  title: 'Actions',
  summary: 'Goal, feedback, result and cancel: long tasks that report progress.',
  code: { file: 'fibonacci_action.py', text: code },
  icon: compose(base, { patch: { cancel: { ghost: true } }, tokens: [{ id: 'f', on: 'feedback', t: 0.5 }] }),
  steps,
};
