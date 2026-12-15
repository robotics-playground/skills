// Text of the drawing sheet: title blocks, panel codes, hint line, keyboard map. Change per product.
import { PRODUCT } from './product.js';

export const SHEET = {
  titleTop: `${PRODUCT.family} // ${PRODUCT.code}`,
  drawing: PRODUCT.drawing,
  revision: PRODUCT.revision,
  sheet: PRODUCT.sheet,
  viewNames: { iso: 'ISOMETRIC VIEW', front: 'FRONT ELEVATION', side: 'SIDE ELEVATION', top: 'PLAN VIEW' },
  bottomTitle: 'ELEVATION — GENERAL ARRANGEMENT',
  productLine: `${PRODUCT.code} // ${PRODUCT.name}`,
  zones: { columns: 6, rows: ['A', 'B', 'C', 'D'] },
  panels: {
    systems: ['SYSTEMS // CONTROL', 'S-01'],
    show: ['SHOW', 'S-02'],
    render: ['RENDER', 'R-03'],
    ortho: ['ORTHOGRAPHIC // LIVE', 'O-04'],
    spec: ['UNIT ID', 'U-05'],
    joints: ['JOINTS // KINEMATICS', 'K-06'],
    camera: ['WRIST CAM // LIVE', 'C-07'],
  },
  hint: ['DRAG · ORBIT', 'WHEEL · ZOOM', 'CLICK MAT · SEND TCP', 'DRAG ◎ · MOVE TARGET', 'SHIFT+DRAG ◎ · HEIGHT', '? · EVERY CONTROL'],
};

/** System toggles (SYSTEMS panel) and view toggles (SHOW panel) with their key letters. */
export const SYSTEMS = [
  { id: 'power', name: 'POWER', key: 'p', states: ['OFF', '6 V'] },
  { id: 'gripper', name: 'GRIPPER', key: 'g', states: ['OPEN', 'CLOSED'] },
  { id: 'camera', name: 'WRIST CAMERA', key: 'c', states: ['OFF', 'LIVE'] },
  { id: 'led', name: 'LED RING', key: 'l', states: ['OFF', 'STATUS'] },
  { id: 'demo', name: 'DEMO ROUTINE', key: 'd', states: ['IDLE', 'RUN'] },
];

export const SHOWS = [
  { id: 'labels', name: 'LABELS', key: 'k' },
  { id: 'dims', name: 'DIMS', key: 'm' },
  { id: 'explode', name: 'EXPLODE', key: 'e' },
  { id: 'section', name: 'SECTION A-A', key: 'x' },
  { id: 'hover', name: 'HOVER HIGHLIGHT + SPEC', key: 'o', wide: true },
];

export const RENDERS = [
  { id: 'shaded', name: 'SHADED', key: '1' },
  { id: 'line', name: 'LINE', key: '2' },
  { id: 'xray', name: 'X-RAY', key: '3' },
];

export const VIEW_BUTTONS = [
  { id: 'iso', name: 'ISO', key: '4' },
  { id: 'front', name: 'FRONT', key: '5' },
  { id: 'side', name: 'SIDE', key: '6' },
  { id: 'top', name: 'TOP', key: '7' },
];

/** Every key, for the ? help sheet. Camera keys come from core Stage (Q / R rotate). */
export const KEYMAP = [
  ...SYSTEMS.map((item) => [item.key.toUpperCase(), item.name]),
  ['H', 'HOME POSE'],
  ...SHOWS.map((item) => [item.key.toUpperCase(), item.name]),
  ...RENDERS.map((item) => [item.key, `RENDER ${item.name}`]),
  ...VIEW_BUTTONS.map((item) => [item.key, `VIEW ${item.name}`]),
  ['← → ↑ ↓', 'NUDGE TARGET 10 MM (X / Y)'],
  ['SHIFT ↑ ↓', 'NUDGE TARGET HEIGHT'],
  ['SPACE', 'PAUSE / RUN'],
  ['[ ]', 'RUN SPEED − / +'],
  ['Q R', 'TURN VIEW 15°'],
  ['F2', 'LOW QUALITY'],
  ['T', 'NEXT VISUAL STYLE'],
  ['?', 'THIS SHEET'],
  ['ESC', 'CLOSE · CLEAR SELECTION'],
];
