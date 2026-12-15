import * as THREE from 'three';
import { SceneBuilder } from '@core/sceneBuilder.js';
import { GEOMETRY, GRIPPER, LENGTHS, PARTS, WORKCELL } from '../data/product.js';
import { maxReach, reachAtHeight } from '../sim/kinematics.js';
import { ARM_STAGES, createArmContext, poseArm } from './armModel.js';
import { linearDimension, radiusDimension, ringOutline } from './dimensions.js';
import { toThree } from './frames.js';
import { buildBlocks, buildGizmo, buildWorkcell } from './workcell.js';

// Builds the whole tour scene stage by stage. `log(name, ms)` receives the measured time of every stage, so the
// loader can show a real build log. The content's animate() steps the simulation and poses the model.

const LED_OFF = new THREE.Color(0x2a2420);
const LED_ORANGE = new THREE.Color(0xff7a2e);
const LED_OLIVE = new THREE.Color(0xa6c25a);
const LED_RED = new THREE.Color(0xff2d1f);

/** Colour of LED `index` (0..23) for the arm state at time t. Pure apart from THREE.Color. */
export function ledColor(index, state, t, out = new THREE.Color()) {
  if (!state.power || !state.led) return out.copy(LED_OFF);
  if (!state.reachable) return out.copy(LED_OFF).lerp(LED_RED, 0.55 + 0.45 * Math.sin(t * 9));
  if (state.demo || state.moving) {
    const head = (t * 18) % 24;
    const distance = (index - head + 24) % 24;
    const level = Math.max(0.12, 1 - distance / 7);
    return out.copy(LED_OFF).lerp(state.demo ? LED_OLIVE : LED_ORANGE, level);
  }
  return out.copy(LED_OFF).lerp(LED_ORANGE, 0.45 + 0.25 * Math.sin(t * 2.2));
}

/** Drafting dimensions in the theme ink (`dims: { ink, paper }`), reach ring in the accent. */
function buildDimensions({ dims = { ink: '#1d2433', paper: 'rgba(242,236,220,0.92)' }, modes = { accent: 0xe2662a } } = {}) {
  const group = new THREE.Group();
  group.name = 'dimensions';
  group.userData.renderRole = 'keep';
  group.userData.noEdges = true;
  const style = { color: Number.parseInt(dims.ink.slice(1), 16), label: { color: dims.ink, paper: dims.paper } };
  const width = GEOMETRY.base.width.value;
  group.add(linearDimension(new THREE.Vector3(75, 0.4, -width / 2), new THREE.Vector3(75, 0.4, width / 2), new THREE.Vector3(34, 0, 0), `${width} BASE`, style));
  group.add(linearDimension(new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, LENGTHS.h0, 0), new THREE.Vector3(0, 0, 112), `${LENGTHS.h0} J2 AXIS`, style));
  group.add(linearDimension(new THREE.Vector3(0, LENGTHS.h0, 0), new THREE.Vector3(maxReach(), LENGTHS.h0, 0), new THREE.Vector3(0, 0, -105), `${maxReach()} MAX REACH`, style));
  const z = WORKCELL.block.size / 2;
  const benchReach = reachAtHeight(z);
  group.add(ringOutline(new THREE.Vector3(0, 0, 0), benchReach, 0.6, { color: modes.accent }));
  group.add(radiusDimension(new THREE.Vector3(0, 0, 0), benchReach, Math.PI * 0.23, 0.8, `R ${Math.round(benchReach)} @ Z ${z}`, style));
  return { group, benchReach };
}

/**
 * Build the scene. options: { sim, clock: { paused, speed }, look (theme scene colours, src/theme.js), log(name, ms),
 * yieldFrame() }. Returns the Stage content plus tour handles (pivots, parts, anchors, gizmo, dims, section targets,
 * camera) and setLook(look): recolour bench, mat, dimensions and gizmo in place (theme switch; the arm keeps its
 * product colours). Call RenderModes.refresh() after it: the dimensions are new meshes.
 */
export async function buildTourScene({ sim, clock, look, log = () => {}, yieldFrame = async () => {} }) {
  const builder = new SceneBuilder();
  const context = createArmContext();
  for (const [name, stage] of ARM_STAGES) {
    const start = performance.now();
    stage(context);
    log(name, performance.now() - start);
    await yieldFrame();
  }
  builder.add(context.root);
  for (const [object, vector] of context.explodes) builder.explode(object, vector);

  let start = performance.now();
  const workcell = buildWorkcell(look);
  const blocks = buildBlocks();
  const gizmo = buildGizmo();
  builder.add(workcell.group);
  builder.add(blocks.group);
  builder.add(gizmo.group);
  log('WORKCELL · BENCH · MAT · TRAY · 3 BLOCKS · PROPS', performance.now() - start);
  await yieldFrame();

  start = performance.now();
  const dims = buildDimensions(look);
  if (look) gizmo.setInk(look.gizmoInk);
  builder.add(dims.group);
  log(`DIMENSIONS · REACH ENVELOPE R ${Math.round(dims.benchReach)}`, performance.now() - start);

  // Lookup groups: PARTS refs (hover spec, isolate) and the tray
  context.root.traverse((object) => { if (object.userData.ref && PARTS[object.userData.ref]) builder.group(object.userData.ref, object); });
  const ledRing = context.root.getObjectByName('ledRing');
  const jack = context.root.getObjectByName('jack');
  context.anchors.push({ text: 'LED RING · 24× WS2812B', object: ledRing, offset: new THREE.Vector3(0, 4, 50) });
  context.anchors.push({ text: 'DC 6 V · USB-C · PWR', object: jack, offset: new THREE.Vector3(0, 6, -30) });
  const trayObject = workcell.group.children.find((child) => child.userData.label?.startsWith('PARTS TRAY'));
  context.anchors.push({ text: 'PARTS TRAY · 3 BLOCKS', object: trayObject?.children[0], offset: new THREE.Vector3(0, 16, 0) });

  // Per-frame: step the simulation, pose the arm, cables, blocks, gizmo, LEDs
  let lastPose = '';
  let cableClock = 0;
  builder.onUpdate((seconds) => {
    if (!clock.paused) sim.step(seconds * clock.speed);
    const state = sim.state;
    const gap = GRIPPER.stroke * (1 - state.gripper);
    poseArm(context, state.q, gap);
    cableClock += seconds;
    const pose = state.q.map((angle) => angle.toFixed(1)).join(',');
    if (pose !== lastPose && cableClock > (clock.low ? 0.12 : 0.04)) {
      context.updateCables();
      lastPose = pose;
      cableClock = 0;
    }
    blocks.update(state.blocks);
    gizmo.set(state.target, state.reachable);
    const status = { ...state, demo: Boolean(state.demo) };
    context.leds.forEach((led, index) => ledColor(index, status, state.time, led.material.color));
  });

  return builder.build(sim, { target: [100, 110, 0], radius: 280, polar: 60, azimuth: 38 }, {
    context,
    pivots: context.pivots,
    armRoot: context.root,
    anchors: context.anchors,
    sectionTargets: context.section,
    wristCamera: context.wristCamera,
    surfaces: workcell.surfaces,
    gizmo,
    dims,
    toThree,
    setLook(next) {
      workcell.setLook(next);
      gizmo.setInk(next.gizmoInk);
      const fresh = buildDimensions(next);
      for (const child of [...dims.group.children]) {
        child.traverse((object) => {
          object.geometry?.dispose();
          object.material?.map?.dispose();
          object.material?.dispose();
        });
      }
      dims.group.clear();
      dims.group.add(...fresh.group.children);
    },
  });
}
