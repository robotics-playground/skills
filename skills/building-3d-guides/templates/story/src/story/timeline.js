// The story timeline: everything the 3D shows is a pure function of the scroll progress (0..1).
//   continuous: camera (target, azimuth, polar, distance), explode channels (lid, gears, base), cut amount;
//   discrete (nearest stop): focus parts (others ghosted), labels, card.
// Keys are one per stop; between stops values ease with a hold near each stop (core keyframes.js).
// No three.js and no DOM here, so the tests can check the whole story without WebGL.

import { holdEase, mixValue, nearestStop, sampleTrack, stopProgress } from '@core/keyframes.js';
import { formatHash, parseHash } from '@core/urlState.js';
import { STOPS } from '../data/story.js';

export const STOP_COUNT = STOPS.length;
export const HOLD = 0.18; // share of each segment the picture rests at a stop (both ends)

/** Groups of part refs used for focus (the rest is ghosted). */
const MOTOR = ['motorCan', 'magnet', 'armature', 'commutator', 'brush', 'motorEndCap', 'motorPinion', 'motorTerminal'];
const GEAR_TRAIN = ['motorPinion', 'gear1', 'gear2', 'gear3', 'outputGear', 'gearPin', 'outputShaft'];
const FEEDBACK = ['outputGear', 'outputShaft', 'outputBushing', 'outputSpline', 'horn', 'hornScrew', 'pot', 'potTrack', 'potWiper'];
const BOARD = ['pcb', 'controlIC', 'hBridge', 'resistor', 'capacitor', 'traces', 'motorTerminal', 'wireGround', 'wirePower', 'wireSignal', 'cableGland'];

/**
 * One key per stop. camera: target [x, y, z] mm, azimuth / polar in degrees (azimuth 0 = looking from +z, the
 * label side), distance mm (for a 16:9 view; see frameDistance). lid / gears / base / cut: 0..1.
 * focus: part refs kept solid (null = everything solid). demo: gears swing slowly on their own.
 */
export const KEYS = [
  { camera: { target: [-4, 17, 0], azimuth: 34, polar: 66, distance: 200 }, lid: 0, gears: 0, base: 0, cut: 0, focus: null, demo: false },
  { camera: { target: [0, 25, 0], azimuth: 20, polar: 70, distance: 155 }, lid: 1, gears: 0, base: 0, cut: 1, focus: null, demo: false },
  { camera: { target: [-6.25, 18, 0], azimuth: 10, polar: 80, distance: 88 }, lid: 1, gears: 0, base: 0, cut: 1, focus: MOTOR, demo: true },
  { camera: { target: [2, 40, 0], azimuth: 28, polar: 50, distance: 108 }, lid: 1, gears: 1, base: 0, cut: 1, focus: GEAR_TRAIN, demo: true },
  { camera: { target: [8.25, 27, 0], azimuth: -18, polar: 76, distance: 100 }, lid: 1, gears: 0.35, base: 0, cut: 1, focus: FEEDBACK, demo: true },
  { camera: { target: [0, -8, 0], azimuth: 26, polar: 44, distance: 112 }, lid: 0, gears: 0, base: 1, cut: 1, focus: BOARD, demo: false },
  { camera: { target: [3, 27, 0], azimuth: 12, polar: 62, distance: 150 }, lid: 0, gears: 0, base: 0, cut: 1, focus: null, demo: false },
  { camera: { target: [-4, 18, 0], azimuth: -28, polar: 62, distance: 190 }, lid: 0, gears: 0, base: 0, cut: 0, focus: null, demo: false },
];

if (KEYS.length !== STOP_COUNT) throw new Error(`timeline: ${KEYS.length} keys for ${STOP_COUNT} stops`);

const CONTINUOUS = ['camera', 'lid', 'gears', 'base', 'cut'];

/** Progress value of stop `index`. */
export const progressOfStop = (index) => stopProgress(index, STOP_COUNT);

/** Nearest stop index for a progress value. */
export const stopAt = (progress) => nearestStop(progress, STOP_COUNT);

/**
 * Full story state at `progress`. options.reducedMotion: snap to the nearest stop (instant cuts, no in-between).
 * Returns { progress, stop, from, to, blend, camera, lid, gears, base, cut, focus, labels, demo }.
 */
export function stateAt(progress, { reducedMotion = false } = {}) {
  const p = Math.min(1, Math.max(0, Number.isFinite(progress) ? progress : 0));
  const stop = stopAt(p);
  const sampleAt = reducedMotion ? progressOfStop(stop) : p;
  const track = (name) => sampleTrack(KEYS.map((key) => key[name]), sampleAt, { hold: HOLD, ease: holdEase });
  const camera = track('camera');
  const state = { progress: p, stop, from: camera.from, to: camera.to, blend: camera.eased };
  for (const name of CONTINUOUS) state[name] = name === 'camera' ? camera.value : track(name).value;
  state.focus = KEYS[stop].focus;
  state.demo = KEYS[stop].demo;
  state.labels = STOPS[stop].labels;
  return state;
}

/** Camera position [x, y, z] (mm) of a camera key: the target plus spherical offset (same maths as three.js). */
export function cameraPosition({ target, azimuth, polar, distance }) {
  const phi = (polar * Math.PI) / 180;
  const theta = (azimuth * Math.PI) / 180;
  return [
    target[0] + distance * Math.sin(phi) * Math.sin(theta),
    target[1] + distance * Math.cos(phi),
    target[2] + distance * Math.sin(phi) * Math.cos(theta),
  ];
}

/** Distance for a viewport: keys are framed for 16:9; tall views move back so the object still fits the width. */
export function frameDistance(distance, aspect) {
  const designed = 16 / 9;
  return aspect >= designed * 0.8 ? distance : distance * ((designed * 0.8) / aspect) ** 0.6;
}

/** Mix two story states (used by tests and for custom transitions). */
export const mixStates = (a, b, t) => mixValue(a, b, t);

// ---- URL hash: #<stop id> ---------------------------------------------------------------------------------

export const HASH_SCHEMA = { stop: { type: 'string', default: STOPS[0].id, primary: true } };

/** Hash text for a stop index ('#outside', '#gears', ...). */
export const hashForStop = (index) => formatHash({ stop: STOPS[index]?.id ?? STOPS[0].id }, HASH_SCHEMA);

/** Stop index from a hash: a stop id (#gears) or a 1-based number (#4). Unknown → 0. */
export function stopFromHash(hash) {
  const { stop } = parseHash(hash, HASH_SCHEMA);
  const byId = STOPS.findIndex((entry) => entry.id === stop);
  if (byId >= 0) return byId;
  const number = Number.parseInt(stop, 10);
  return Number.isFinite(number) && number >= 1 && number <= STOP_COUNT ? number - 1 : 0;
}
