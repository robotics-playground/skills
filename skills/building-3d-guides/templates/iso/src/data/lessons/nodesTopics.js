import { compose, span } from '../helpers.js';

const code = `
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Talker(Node):
    def __init__(self):
        super().__init__('talker')
        self.pub = self.create_publisher(String, 'chatter', 10)
        self.count = 0
        self.create_timer(0.5, self.tick)

    def tick(self):
        msg = String(data=f'hello {self.count}')
        self.pub.publish(msg)
        self.count += 1


class Listener(Node):
    def __init__(self):
        super().__init__('listener')
        self.create_subscription(String, 'chatter', self.on_msg, 10)

    def on_msg(self, msg):
        self.get_logger().info(f'heard: {msg.data}')
`;

const NODE = [2.4, 2.4, 1.5];
const nodes = [
  { id: 'talker', at: [0, 0], size: NODE, text: 'talker', caption: 'node' },
  { id: 'listener', at: [6.6, -6.6], size: NODE, text: 'listener', caption: 'node' },
];
const topic = { id: 'chatter', at: [3.4, -3.2], size: [2.2, 2.2, 0.22], flat: true, text: '/chatter' };
const wired = compose({ nodes }, {
  nodes: [topic],
  edges: [
    { id: 'pub', from: 'talker', to: 'chatter' },
    { id: 'sub', from: 'chatter', to: 'listener' },
  ],
});

const steps = [
  {
    id: 'nodes',
    title: 'A node does one job',
    kind: 'CONCEPT',
    text: [
      'A ROS 2 program is a set of nodes. Each node has one job: read a sensor, plan a path, drive a motor.',
      'Here there are two nodes. The talker makes text messages. The listener prints them. They do not know about each other yet.',
    ],
    lines: [span(code, 'class Talker', "super().__init__('talker')"), span(code, 'class Listener', "super().__init__('listener')")],
    scene: compose({ nodes }, { highlight: ['talker', 'listener'] }),
    state: { title: 'Graph', rows: [
      { label: 'Nodes', chips: ['talker', 'listener'] },
      { label: 'Topics', value: 'none' },
    ] },
  },
  {
    id: 'topic',
    title: 'A topic is a named channel',
    kind: 'STEP',
    text: [
      'The talker creates a publisher on the topic chatter. The listener creates a subscription on the same name.',
      'ROS 2 finds the two ends by name and message type, and connects them. Neither node names the other.',
    ],
    notice: 'Name and type must both match. A subscription to chatter with a different message type gets nothing.',
    lines: [span(code, 'create_publisher'), span(code, 'create_subscription')],
    scene: compose(wired, { highlight: ['chatter', 'pub', 'sub'] }),
    state: { title: 'Topic /chatter', rows: [
      { label: 'Type', value: 'std_msgs/msg/String' },
      { label: 'Publishers', value: 1 },
      { label: 'Subscriptions', value: 1 },
    ] },
  },
  {
    id: 'publish',
    title: 'The timer fires, the talker publishes',
    kind: 'STEP',
    text: [
      'Every 0.5 s the timer calls tick(). It fills a String message and calls publish().',
      'publish() returns at once. The middleware carries the message; the talker does not wait for anyone.',
    ],
    lines: [span(code, 'self.create_timer'), span(code, 'def tick', 'self.count += 1')],
    scene: compose(wired, { tokens: [{ id: 'm0', on: 'pub', t: 0.55 }], highlight: ['talker', 'm0'] }),
    state: { title: 'Messages', rows: [
      { label: 'Sent', chips: ['hello 0'], tone: 'active' },
      { label: 'Heard', value: '–' },
    ] },
  },
  {
    id: 'callback',
    title: 'The subscription callback runs',
    kind: 'STEP',
    text: [
      'The message reaches the listener. Its callback on_msg() runs with the message as the argument.',
      'Callbacks run when the node spins: rclpy.spin(node) waits for work and calls the right callback.',
    ],
    lines: [span(code, 'def on_msg', 'heard:')],
    scene: compose(wired, { tokens: [{ id: 'm0', onNode: 'listener' }], highlight: ['listener', 'm0'] }),
    state: { title: 'Messages', rows: [
      { label: 'Sent', chips: ['hello 0'] },
      { label: 'Heard', chips: ['hello 0'], tone: 'active' },
    ] },
  },
  {
    id: 'fan-out',
    title: 'More listeners, same talker',
    kind: 'STEP',
    text: [
      'Start a second node that subscribes to chatter. Each subscription gets its own copy of every message.',
      'The talker code does not change. Publishers and subscriptions can come and go at any time.',
    ],
    lines: [span(code, 'create_subscription')],
    scene: compose(wired, {
      nodes: [{ id: 'logger', at: [10.8, -0.8], size: NODE, text: 'logger', caption: 'node' }],
      edges: [{ id: 'sub2', from: 'chatter', to: 'logger' }],
      tokens: [{ id: 'm1', on: 'sub', t: 0.6 }, { id: 'm1b', on: 'sub2', t: 0.6 }],
      highlight: ['logger', 'sub2', 'm1', 'm1b'],
    }),
    state: { title: 'Topic /chatter', rows: [
      { label: 'Publishers', value: 1 },
      { label: 'Subscriptions', value: 2, tone: 'active' },
      { label: 'Copies of hello 1', value: 2 },
    ] },
  },
  {
    id: 'inspect',
    title: 'Look at it from the shell',
    kind: 'CONCEPT',
    text: [
      'ros2 node list shows the running nodes. ros2 topic list shows the topics.',
      'ros2 topic echo /chatter prints each message. ros2 topic info /chatter counts the publishers and subscriptions.',
    ],
    lines: [span(code, 'create_publisher'), span(code, 'create_subscription')],
    scene: compose(wired, {
      nodes: [{ id: 'logger', at: [10.8, -0.8], size: NODE, text: 'logger', caption: 'node' }],
      edges: [{ id: 'sub2', from: 'chatter', to: 'logger' }],
      chips: [{ id: 'echo', anchor: 'chatter', text: 'ros2 topic echo /chatter', dy: -46, leader: true, tone: 'active' }],
      highlight: ['chatter'],
    }),
    state: { title: 'ros2 topic info /chatter', rows: [
      { label: 'Type', value: 'std_msgs/msg/String' },
      { label: 'Publisher count', value: 1 },
      { label: 'Subscription count', value: 2 },
    ] },
  },
];

export const nodesTopics = {
  id: 'nodes-topics',
  title: 'Nodes and Topics',
  summary: 'Publisher, topic, subscription: how two nodes share messages without knowing each other.',
  code: { file: 'talker_listener.py', text: code },
  icon: compose(wired, { tokens: [{ id: 'm', on: 'pub', t: 0.5 }], highlight: ['chatter'] }),
  steps,
};
