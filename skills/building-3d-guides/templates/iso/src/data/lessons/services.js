import { compose, span } from '../helpers.js';

const code = `
import rclpy
from rclpy.node import Node
from example_interfaces.srv import AddTwoInts


class Adder(Node):
    def __init__(self):
        super().__init__('adder')
        self.create_service(AddTwoInts, 'add_two_ints', self.add)

    def add(self, request, response):
        response.sum = request.a + request.b
        return response


class Asker(Node):
    def __init__(self):
        super().__init__('asker')
        self.client = self.create_client(AddTwoInts, 'add_two_ints')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('waiting for adder...')

    def ask(self, a, b):
        request = AddTwoInts.Request(a=a, b=b)
        return self.client.call_async(request)


# asker = Asker()
# future = asker.ask(2, 3)
# rclpy.spin_until_future_complete(asker, future)
# print(future.result().sum)  # 5
`;

const NODE = [2.6, 2.6, 1.5];
const base = {
  nodes: [
    { id: 'asker', at: [0, 0], size: NODE, text: 'asker', caption: 'client' },
    { id: 'adder', at: [6.8, -6.8], size: NODE, text: 'adder', caption: 'server' },
  ],
  edges: [
    { id: 'request', from: 'asker', to: 'adder', offset: -0.7, text: 'request', labelDy: -16, labelAt: 0.25 },
    { id: 'response', from: 'adder', to: 'asker', offset: -0.7, text: 'response', labelDy: 18, labelAt: 0.25 },
  ],
  chips: [{ id: 'name', at: [4.7, -2.1, 0], text: '/add_two_ints', tone: 'ink', dy: -64 }],
};
const ghostLinks = { request: { ghost: true, dashed: true }, response: { ghost: true, dashed: true } };

const steps = [
  {
    id: 'pair',
    title: 'One question, one answer',
    kind: 'CONCEPT',
    text: [
      'A service is a request and a response with a name. The server answers; a client asks when it needs to.',
      'A topic streams data to anyone. A service is a call: one request, one response, back to the caller only.',
    ],
    lines: [span(code, 'create_service'), span(code, 'create_client')],
    scene: compose(base, { patch: ghostLinks, highlight: ['adder'] }),
    state: { title: 'Service', rows: [
      { label: 'Name', value: '/add_two_ints' },
      { label: 'Type', value: 'example_interfaces/srv/AddTwoInts' },
      { label: 'Request', sub: 'int64 a, int64 b', value: '–' },
      { label: 'Response', sub: 'int64 sum', value: '–' },
    ] },
  },
  {
    id: 'wait',
    title: 'Wait until the server is there',
    kind: 'STEP',
    text: [
      'The client cannot know if the server runs yet. wait_for_service() returns True when it is found.',
      'The loop here tries for 1 s at a time and logs while it waits.',
    ],
    lines: [span(code, 'self.client = ', "waiting for adder")],
    scene: compose(base, { patch: { response: { ghost: true, dashed: true }, request: { dashed: true } }, highlight: ['asker'] }),
    state: { title: 'Client', rows: [
      { label: 'Server found', value: 'yes', tone: 'active' },
      { label: 'Future', value: '–' },
    ] },
  },
  {
    id: 'request',
    title: 'Send the request',
    kind: 'STEP',
    text: [
      'call_async() sends the request and returns a future at once. The future is empty until the answer comes.',
      'The caller keeps spinning; the response arrives as an event like any other.',
    ],
    notice: 'Do not wait for a service response inside another callback of a single-threaded executor. The response can never be processed, and the node hangs.',
    lines: [span(code, 'def ask', 'call_async')],
    scene: compose(base, { patch: { response: { ghost: true, dashed: true } }, tokens: [{ id: 'req', on: 'request', t: 0.55 }], highlight: ['request', 'req'] }),
    state: { title: 'Call', rows: [
      { label: 'Request', value: 'a = 2, b = 3', tone: 'active' },
      { label: 'Future', value: 'pending' },
    ] },
  },
  {
    id: 'serve',
    title: 'The server callback runs',
    kind: 'STEP',
    text: [
      'The server gets the request and an empty response. Its callback fills response.sum and returns it.',
      'Keep server callbacks short: while it runs, this server answers nobody else (on a single thread).',
    ],
    lines: [span(code, 'def add', 'return response')],
    scene: compose(base, { patch: { response: { ghost: true, dashed: true } }, tokens: [{ id: 'req', onNode: 'adder' }], highlight: ['adder', 'req'] }),
    state: { title: 'Server', rows: [
      { label: 'request.a + request.b', value: '2 + 3' },
      { label: 'response.sum', value: 5, tone: 'active' },
    ] },
  },
  {
    id: 'response',
    title: 'The answer comes back',
    kind: 'STEP',
    text: [
      'The response travels back to the one client that asked. The future is now done.',
      'spin_until_future_complete() spins the node until that moment; future.result().sum is 5.',
    ],
    lines: [span(code, '# future = asker.ask', '# print(future.result')],
    scene: compose(base, { tokens: [{ id: 'req', on: 'response', t: 0.7, tone: 'ok' }], highlight: ['response', 'asker'] }),
    state: { title: 'Call', rows: [
      { label: 'Request', value: 'a = 2, b = 3' },
      { label: 'Future', value: 'done', tone: 'active' },
      { label: 'Result sum', value: 5 },
    ] },
  },
];

export const services = {
  id: 'services',
  title: 'Services',
  summary: 'Request and response: a call with one answer, and why you must not block on it.',
  code: { file: 'add_two_ints.py', text: code },
  icon: compose(base, { remove: ['name'], tokens: [{ id: 't', on: 'request', t: 0.5 }] }),
  steps,
};
