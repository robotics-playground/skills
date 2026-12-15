import '@fontsource/barlow/400.css';
import '@fontsource/barlow/500.css';
import '@fontsource/barlow-semi-condensed/600.css';
import '@fontsource/barlow-semi-condensed/700.css';
import '@fontsource/jetbrains-mono/500.css';
import '@core/core.css';
import './style.css';

import * as THREE from 'three';
import { Cutaway, sectionPlane } from '@core/cutaway.js';
import { bindKeys } from '@core/keys.js';
import { LeaderLabels } from '@core/leaderLabels.js';
import { attachQuality } from '@core/quality.js';
import { prefersReducedMotion, ScrollStory } from '@core/scrollStory.js';
import { Selection } from '@core/selection.js';
import { Stage } from '@core/stage.js';
import { applyTheme, getTheme } from '@core/themes.js';
import { writeUrlState } from '@core/urlState.js';
import { PARTS, SERVO } from './data/servo.js';
import { STOPS } from './data/story.js';
import { ServoSim } from './sim/servo.js';
import { frameDistance, HASH_SCHEMA, stateAt, STOP_COUNT, stopFromHash } from './story/timeline.js';
import { buildStoryScene } from './three/storyScene.js';
import { createControlPanel } from './ui/controlPanel.js';
import { renderCards, renderHelp, renderRail, renderSpacers, setActiveStop } from './ui/cards.js';
import { createSound } from './ui/sound.js';

const $ = (id) => document.getElementById(id);
const DEG = Math.PI / 180;
const MOBILE = 760; // px: card becomes a bottom sheet, rail a row of dots
const CUT_FAR = SERVO.body.width.value / 2 + 3; // plane offset with nothing cut

const reducedMotion = prefersReducedMotion();
document.documentElement.classList.toggle('reduced-motion', reducedMotion);

// ---- DOM ------------------------------------------------------------------------------------------------
renderSpacers($('scroll'), STOPS);
const cards = renderCards($('cards'), STOPS);
renderHelp($('help'));
let story = null;
const rail = renderRail($('rail'), STOPS, (index) => story?.goTo(index));
const sound = createSound($('sound'));

// ---- Theme + 3D -----------------------------------------------------------------------------------------
// Core theme "dark-lab" (style recipe "Dark lab"): CSS tokens, physical look, tone mapping, lights. The fonts
// are swapped for the ones this shell bundles; the floor stays the shell's own studio floor (storyScene.js).
const THEME = { ...getTheme('dark-lab'), fonts: { heading: 'Barlow Semi Condensed', body: 'Barlow', mono: 'JetBrains Mono' } };
applyTheme(THEME, { root: document.documentElement }); // also setLook('physical') before any part is built
const stage = new Stage($('stage'), { camera: 'perspective', fov: 30, ground: false, mouse: 'orbit', keys: false });
applyTheme(THEME, { stage, floor: false });
// The camera belongs to the timeline: no orbit, and touch on the canvas scrolls the page.
stage.controls.enabled = false;
stage.renderer.domElement.style.touchAction = 'pan-y';
const content = buildStoryScene(stage);
stage.setContent(content);
const quality = attachQuality(stage);

const plane = sectionPlane([0, 0, -1], CUT_FAR);
const cutaway = new Cutaway(stage.renderer, { plane, targets: content.model.cutTargets, capColor: 0x313844, hatchColor: 0x7d93ab });
const selection = new Selection(stage, { tooltip: $('tooltip'), brackets: false });
const labels = new LeaderLabels($('labels'), stage, {
  offset: 56,
  rowHeight: 28,
  bounds: () => labelBounds,
  center: () => labelCenter,
});

const sim = new ServoSim();
const panel = createControlPanel($('control'), sim);

// ---- Layout per viewport -------------------------------------------------------------------------------
let labelBounds = { left: 8, top: 8, right: 100, bottom: 100 };
let labelCenter = { x: 50, y: 50 };
let mobile = false;
let lastSize = '';
function layout() {
  const width = stage.width;
  const height = stage.height;
  const size = `${width}x${height}`;
  if (size === lastSize) return;
  lastSize = size;
  mobile = width < MOBILE;
  // Shift the picture away from the card: right on desktop, up on phones (setViewOffset moves the frame).
  const camera = stage.camera;
  if (mobile) camera.setViewOffset(width, height, 0, height * 0.17, width, height);
  else camera.setViewOffset(width, height, -width * 0.13, 0, width, height);
  camera.updateProjectionMatrix();
  updateLabelBounds();
}

/** Room for the name tags: between the card and the rail (desktop), above the card sheet (phones). */
function updateLabelBounds() {
  const width = stage.width;
  const height = stage.height;
  const card = cards[Math.max(activeStop, 0)];
  const railBox = $('rail').getBoundingClientRect();
  labelBounds = mobile
    ? { left: 8, top: 84, right: width - 8, bottom: height * 0.54 - 8 } // card sheet: max 46vh
    : { left: 24 + card.offsetWidth + 20, top: 70, right: railBox.left - 16, bottom: height - 70 };
}

// ---- Story state ----------------------------------------------------------------------------------------
let activeStop = -1;
let appliedFocus;
let appliedCut = false;

function focusObjects(refs) {
  return refs ? refs.flatMap((ref) => content.objects(ref)) : null;
}

/** Material swappers in a fixed order: isolate off -> cutaway -> isolate on (core README). */
function applyMaterials(focus, cutOn) {
  if (focus === appliedFocus && cutOn === appliedCut) return;
  selection.restore();
  cutaway.enable(cutOn);
  selection.isolate(focusObjects(focus));
  appliedFocus = focus;
  appliedCut = cutOn;
}

function showStop(index) {
  if (index === activeStop) return;
  activeStop = index;
  setActiveStop(index, cards, rail);
  updateLabelBounds();
  const stop = STOPS[index];
  const refs = mobile ? stop.labels.slice(0, 3) : stop.labels;
  labels.set(refs.map((ref) => ({ id: ref, text: PARTS[ref].name, point: () => content.anchor(ref) })));
  writeUrlState({ stop: stop.id }, HASH_SCHEMA);
  $('hint').classList.toggle('gone', index > 0);
  sound.tick(440 + index * 40);
}

// ---- Scroll, keys, hash ---------------------------------------------------------------------------------
story = new ScrollStory({ count: STOP_COUNT, reducedMotion });
story.onStop(showStop);
const first = stopFromHash(location.hash);
requestAnimationFrame(() => {
  story.goTo(first, { instant: true });
  showStop(story.index);
});
// A hover tooltip would stay where the part was before the scroll moved the camera.
addEventListener('scroll', () => { if (selection.hovered) selection.setHover(null); }, { passive: true });
addEventListener('hashchange', () => story.goTo(stopFromHash(location.hash), { instant: true }));

const help = $('help');
const openHelp = (open = help.hidden) => {
  help.hidden = !open;
  if (open) help.querySelector('[data-close]').focus(); else $('help-open').focus();
};
$('help-open').addEventListener('click', () => openHelp(true));
help.addEventListener('click', (event) => { if (event.target === help || event.target.closest('[data-close]')) openHelp(false); });

const keyMap = {
  arrowdown: () => story.next(),
  pagedown: () => story.next(),
  ' ': () => story.next(),
  arrowup: () => story.back(),
  pageup: () => story.back(),
  home: () => story.goTo(0),
  end: () => story.goTo(STOP_COUNT - 1),
  m: () => sound.toggle(),
  '?': () => openHelp(),
  escape: () => openHelp(false),
};
for (let i = 1; i <= STOP_COUNT; i += 1) keyMap[String(i)] = () => story.goTo(i - 1);
// While the key map is open only ? and Esc work, so the story does not move behind the dialog.
bindKeys(Object.fromEntries(Object.entries(keyMap).map(([key, action]) => [key, (event) => {
  if (!help.hidden && key !== '?' && key !== 'escape') return;
  action(event);
}])));

// ---- Frame loop -----------------------------------------------------------------------------------------
const target = new THREE.Vector3();
let demoClock = 0;
stage.onFrame((seconds) => {
  layout();
  const progress = story.update(seconds);
  const state = stateAt(progress, { reducedMotion });

  // Camera from the timeline.
  const { camera: key } = state;
  target.set(...key.target);
  stage.placeCamera(target, key.azimuth * DEG, key.polar * DEG, frameDistance(key.distance, stage.width / stage.height));
  labelCenter = stage.project(target);

  // Servo: the slider owns the pulse at the control-loop stop; the demo sweeps the gears at the inside stops.
  if (state.stop !== 6 || !panel.touched) {
    let pulse = SERVO.pulse.centre.value;
    if (state.demo && !reducedMotion) {
      demoClock += seconds;
      pulse += 260 * Math.sin(demoClock * 0.9);
    }
    sim.setPulse(pulse);
    if (state.stop !== 6) panel.show(pulse);
  }
  sim.step(seconds);
  if (state.stop === 6) panel.update();

  content.apply(state, sim.state.angle);
  plane.constant = CUT_FAR * (1 - state.cut);
  applyMaterials(state.focus, state.cut > 0.002);

  // Labels show while the reader rests at a stop and fade out between stops.
  const rest = 1 - Math.min(1, Math.abs(progress * (STOP_COUNT - 1) - state.stop) * 2);
  $('labels').style.opacity = String(Math.min(1, Math.max(0, (rest - 0.55) * 4)));
  labels.update();
  document.documentElement.style.setProperty('--progress', progress.toFixed(4));
});

// Browser checks (playwright): the live objects.
window.__story = { stage, story, sim, content, cutaway, selection, quality, stateAt, goTo: (i, o) => story.goTo(i, o) };
