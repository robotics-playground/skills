import * as THREE from 'three';
import { textTexture } from '@core/geometry.js';
import { setOffset } from '@core/motion.js';
import { GEARS } from '../data/servo.js';
import { gearAngles } from '../sim/gears.js';
import { buildServo } from './servoModel.js';

// The scene the story drives: the servo, a dark studio floor and a rim light. `apply(state, outputAngle)` sets
// every explode channel, the gear-pin length, the cable and all spinning parts from the timeline state and the
// simulated output angle. Nothing animates on its own here.

const DEG = Math.PI / 180;
export const BOARD_DROP = 11; // mm, must match the 'base' vector of the board in servoModel.js

function studioFloor(y) {
  const size = 900;
  const texture = textTexture((context, w, h) => {
    context.fillStyle = '#0d1016';
    context.fillRect(0, 0, w, h);
    context.strokeStyle = 'rgba(120, 160, 200, 0.10)';
    context.lineWidth = 1;
    const step = w / 90; // 10 mm grid
    for (let i = 0; i <= 90; i += 1) {
      context.beginPath(); context.moveTo(i * step, 0); context.lineTo(i * step, h); context.stroke();
      context.beginPath(); context.moveTo(0, i * step); context.lineTo(w, i * step); context.stroke();
    }
  }, 2048, 2048);
  const alpha = textTexture((context, w, h) => {
    const gradient = context.createRadialGradient(w / 2, h / 2, 0, w / 2, h / 2, w / 2);
    gradient.addColorStop(0, '#ffffff');
    gradient.addColorStop(0.35, '#bbbbbb');
    gradient.addColorStop(1, '#000000');
    context.fillStyle = gradient;
    context.fillRect(0, 0, w, h);
  }, 512, 512);
  alpha.colorSpace = THREE.NoColorSpace;
  const floor = new THREE.Mesh(
    new THREE.PlaneGeometry(size, size),
    new THREE.MeshStandardMaterial({ map: texture, alphaMap: alpha, transparent: true, roughness: 0.8, metalness: 0, depthWrite: false }),
  );
  floor.rotation.x = -Math.PI / 2;
  floor.position.y = y;
  floor.receiveShadow = true;
  floor.raycast = () => {};
  floor.renderOrder = -1;
  return floor;
}

export function buildStoryScene(stage) {
  const model = buildServo();
  const floor = studioFloor(model.floorY);
  stage.scene.add(floor);
  const rim = new THREE.DirectionalLight(0x8fc8ff, 1.5);
  rim.position.set(-140, 90, -160);
  const fill = new THREE.DirectionalLight(0xffd9b0, 0.35);
  fill.position.set(160, 40, 120);
  stage.scene.add(rim, fill);

  const boxes = new Map();
  const scratch = new THREE.Box3();

  const content = {
    root: model.root,
    view: { target: [0, 18, 0], radius: 70 },
    model,
    /** Every object of a part ref. */
    objects: (ref) => model.refs.get(ref) ?? [],
    /** World centre of the first object of a part ref (label anchor). */
    anchor(ref) {
      const object = model.refs.get(ref)?.[0];
      if (!object) throw new Error(`No part ${ref}`);
      if (!boxes.has(ref)) boxes.set(ref, new THREE.Vector3());
      return scratch.setFromObject(object).getCenter(boxes.get(ref));
    },
    apply(state, outputAngle) {
      for (const name of ['lid', 'gears', 'base']) {
        const amount = state[name];
        for (const { object, vector } of model.channels[name]) setOffset(object, `story:${name}`, vector.clone().multiplyScalar(amount));
      }
      model.gearPin.mesh.scale.y = model.gearPin.length + model.gearPin.spreadTop * state.gears;
      model.rebuildCable(BOARD_DROP * state.base);
      const angles = gearAngles(outputAngle, GEARS);
      model.spin.output.rotation.y = outputAngle * DEG;
      model.spin.rotor.rotation.y = (angles.motorPinion % 360) * DEG;
      for (const [id, group] of Object.entries(model.spin.gears)) group.rotation.y = (angles[id] % 360) * DEG;
    },
  };
  return content;
}
