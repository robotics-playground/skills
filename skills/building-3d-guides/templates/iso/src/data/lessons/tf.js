import { compose, span } from '../helpers.js';
import { composeChain } from '../models.js';

const code = `
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


class LaserInMap(Node):
    def __init__(self):
        super().__init__('laser_in_map')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_timer(1.0, self.lookup)

    def lookup(self):
        try:
            t = self.buffer.lookup_transform('map', 'laser', Time())
        except TransformException as error:
            self.get_logger().warn(f'no transform yet: {error}')
            return
        p = t.transform.translation
        self.get_logger().info(f'laser in map: {p.x:.2f} {p.y:.2f} {p.z:.2f}')
`;

/** Example frame tree: parent and offset (metres, no rotation) of each frame. */
export const FRAMES = {
  map: { parent: null, offset: [0, 0, 0] },
  odom: { parent: 'map', offset: [0.4, 0.1, 0] },
  base_link: { parent: 'odom', offset: [2.5, 1.2, 0] },
  laser: { parent: 'base_link', offset: [0.2, 0, 0.3] },
  camera: { parent: 'base_link', offset: [0.25, 0, 0.5] },
};
const lookup = composeChain(FRAMES, 'laser', 'map');
const metres = (values) => values.map((v) => v.toFixed(2)).join(', ');

const TILE = [2.0, 2.0, 0.3];
const LEVEL = 3.3;
const tiles = [
  { id: 'map', at: [0, 0, 0], size: TILE, text: 'map', face: 'top', ring: false },
  { id: 'odom', at: [0, 0, LEVEL], size: TILE, text: 'odom', face: 'top', ring: false },
  { id: 'base_link', at: [0, 0, LEVEL * 2], size: TILE, text: 'base_link', face: 'top', ring: false },
  { id: 'laser', at: [2.7, -2.7, LEVEL * 3], size: TILE, text: 'laser', face: 'top', ring: false },
  { id: 'camera', at: [-2.7, 2.7, LEVEL * 3], size: TILE, text: 'camera', face: 'top', ring: false },
];
const links = [
  { id: 'map-odom', from: 'map', to: 'odom', stem: true },
  { id: 'odom-base', from: 'odom', to: 'base_link', stem: true },
  { id: 'base-laser', from: 'base_link', to: 'laser', stem: true },
  { id: 'base-camera', from: 'base_link', to: 'camera', stem: true },
];
const frames = { nodes: tiles };
const tree = compose(frames, { edges: links });
const side = (id, text, tone = 'plain') => ({ id: `${id}-who`, anchor: id, text, tone, dx: 140, dy: 30, leader: true });

const steps = [
  {
    id: 'frames',
    title: 'Every part has a frame',
    kind: 'CONCEPT',
    text: [
      'A frame is a named coordinate system: x forward, y left, z up. The laser sees points in its own frame; the planner wants them in map.',
      'tf2 keeps how each frame sits relative to another, so any node can convert between them.',
    ],
    lines: [span(code, 'self.buffer = Buffer()', 'TransformListener')],
    scene: compose(frames, { highlight: ['laser', 'map'] }),
    state: { title: 'Frames', rows: [{ label: 'Known frames', chips: Object.keys(FRAMES) }] },
  },
  {
    id: 'tree',
    title: 'One parent each: a tree',
    kind: 'STEP',
    text: [
      'Each frame has exactly one parent. map is the root here; base_link has two children, laser and camera.',
      'Because it is a tree, there is exactly one path between any two frames.',
    ],
    lines: [span(code, 'TransformListener(self.buffer')],
    scene: compose(tree, { highlight: ['map-odom', 'odom-base', 'base-laser', 'base-camera'] }),
    state: { title: 'Parents', rows: Object.entries(FRAMES).map(([name, entry]) => ({ label: name, value: entry.parent ?? 'root' })) },
  },
  {
    id: 'publishers',
    title: 'Who publishes each link',
    kind: 'STEP',
    text: [
      'Links that move go on /tf: odometry publishes odom → base_link, localization publishes map → odom.',
      'Links fixed to the robot go on /tf_static, usually from robot_state_publisher and the URDF. They are sent once and kept.',
    ],
    lines: [span(code, 'TransformListener(self.buffer')],
    scene: compose(tree, {
      patch: { 'base-laser': { dashed: true }, 'base-camera': { dashed: true } },
      chips: [
        side('odom', '/tf · localization'),
        side('base_link', '/tf · odometry'),
        side('laser', '/tf_static · URDF', 'ink'),
      ],
      highlight: ['map-odom', 'odom-base'],
    }),
    state: { title: 'Sources', rows: [
      { label: 'map → odom', sub: '/tf', value: 'localization' },
      { label: 'odom → base_link', sub: '/tf', value: 'odometry' },
      { label: 'base_link → laser', sub: '/tf_static', value: 'URDF' },
      { label: 'base_link → camera', sub: '/tf_static', value: 'URDF' },
    ] },
  },
  {
    id: 'lookup',
    title: 'Look up laser in map',
    kind: 'STEP',
    text: [
      "lookup_transform('map', 'laser', ...) walks the tree from laser up to map and chains the links on the way.",
      `Here it chains ${lookup.chain.length - 1} links. The laser origin is at (${metres(lookup.translation)}) m in map (this example has no rotations).`,
    ],
    lines: [span(code, 'lookup_transform'), span(code, 'p = t.transform.translation', 'laser in map')],
    scene: compose(tree, {
      patch: Object.fromEntries(lookup.chain.map((id, i) => [id, { badge: i + 1 }])),
      remove: ['camera', 'base-camera'],
      highlight: [...lookup.chain, 'map-odom', 'odom-base', 'base-laser'],
    }),
    state: { title: 'Lookup', rows: [
      { label: 'Chain', chips: lookup.chain },
      { label: 'Links chained', value: lookup.chain.length - 1 },
      { label: 'laser in map', sub: 'x, y, z (m)', value: metres(lookup.translation), tone: 'active' },
    ] },
  },
  {
    id: 'time',
    title: 'Lookups happen at a time',
    kind: 'STEP',
    text: [
      'Time() asks for the latest transform that is available. A time stamp asks for the tree as it was at that moment.',
      'If a link is missing or too old, lookup_transform raises a TransformException. Catch it and try again later.',
    ],
    notice: "Frame names have no leading slash in ROS 2: use 'map', not '/map'.",
    lines: [span(code, 'try:', 'return')],
    scene: compose(tree, {
      patch: { 'map-odom': { dashed: true, tone: 'warn' }, odom: { tone: 'warn' } },
      chips: [side('odom', 'no map → odom yet?', 'warn')],
      highlight: [],
    }),
    state: { title: 'Lookup', rows: [
      { label: 'Time()', value: 'latest available' },
      { label: 'Missing link', value: 'TransformException', tone: 'warn' },
    ] },
  },
];

export const tf = {
  id: 'tf-tree',
  title: 'TF Tree',
  summary: 'Frames as a tree, who publishes each link, and how a lookup chains them.',
  code: { file: 'laser_in_map.py', text: code },
  icon: compose(tree, { remove: ['camera', 'base-camera'], highlight: ['laser'] }),
  steps,
};
