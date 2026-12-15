import * as THREE from 'three';
import { channelColumn, ROW } from '../board/layout.js';
import { radialVector } from '@core/explode.js';
import { topOf } from '@core/part.js';
import { hole } from './boardModel.js';
import { LessonSceneBuilder } from './lessonBuilder.js';
import { ghostBox, ledStrip, machinePlaceholder } from './parts/mechanical.js';

// Placement in the coordinates of the machine model (mm). Without a model the placeholder table is used:
// top surface y = 0, back panel front face z = -130. With a real model, read every value from the
// sub-mesh bounding boxes in public/models/machine-parts.json, never from the whole assembly box, and
// check each placement on a screenshot (references/machine-model.md).
const BOX = {
  case: { width: 64, height: 22, depth: 56, position: [-120, 0, -95] }, // estimate; case not designed
  board: { position: [-120, 5, -95] },
};
const STRIPS = [
  { start: [-60, 160, -129], label: 'LED strip 1 · under the shelf edge (example)' },
  { start: [-60, 130, -129], label: 'LED strip 2 (example)' },
];
const STRIP_LENGTH = 200; // BOM
const CABLE_COLOR = 0x5b6b7d;
const CABLE_RADIUS = 1.4; // 2.8 mm two-core cable (estimate)
const SPARE_METRES = 0.1; // cut the measured run plus 10 cm

/** Cable waypoints from the plug to the strip start, up the back panel. */
function cableRoute(plug, strip) {
  const v = (x, y, z) => new THREE.Vector3(x, y, z);
  return [plug, v(plug.x, plug.y + 8, plug.z), v(plug.x, plug.y + 8, -126), v(strip.x - 20, strip.y, -126), strip];
}

export function machineScene(simulation, { machine } = {}) {
  const builder = new LessonSceneBuilder();
  const base = machine ?? machinePlaceholder('Machine placeholder · run npm run machine-model -- <file.step>');
  builder.root.add(base);
  builder.group('machine', base);

  const { width, height, depth, position } = BOX.case;
  const caseGhost = builder.add(ghostBox(`Controller box · about ${width} x ${height} x ${depth} mm (estimate), case not designed`, width, height, depth), position);
  builder.anchor('box', () => topOf(caseGhost));
  builder.group('case', caseGhost);
  builder.explode(caseGhost, [0, 40, 0]);
  const board = builder.addBoard({}, BOX.board.position);
  builder.root.updateMatrixWorld(true);

  STRIPS.forEach((spec, index) => {
    const strip = ledStrip(spec.label, STRIP_LENGTH, { ref: `LED${index + 1}` });
    strip.rotation.x = Math.PI / 2; // lies on the vertical panel, LEDs toward the viewer (+z)
    strip.position.set(...spec.start);
    builder.root.add(strip);
    builder.onUpdate((_seconds, state) => strip.userData.setBrightness(state.channels[index].shown));
    builder.anchor(`strip${index + 1}`, () => strip.localToWorld(new THREE.Vector3(STRIP_LENGTH / 2, 0, 0)));

    const plug = board.group.localToWorld(hole(channelColumn(index + 1) + 2.5, ROW.plugs, 10));
    const cable = builder.wire(cableRoute(plug, new THREE.Vector3(...spec.start)), CABLE_COLOR, CABLE_RADIUS, 8);
    const metres = cable.userData.curve.getLength() / 1000;
    cable.userData.label = `LED ${index + 1} cable · route ≈ ${metres.toFixed(2)} m, cut ${(metres + SPARE_METRES).toFixed(2)} m (estimate)`;
    builder.group(`LED${index + 1}`, strip);
    builder.group('cables', cable);
    builder.explode(strip, radialVector([spec.start[0], 0, spec.start[2] + 1], [spec.start[0], 0, spec.start[2]], { distance: 30 }));
    if (index === 0) builder.anchor('cables', () => cable.userData.curve.getPointAt(0.5));
  });

  return builder.build(simulation, { target: [-80, 80, -100], radius: 190, azimuth: -30, polar: 60 });
}
