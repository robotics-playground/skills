import * as THREE from 'three';
import { box, cylinder, decal, mesh, roundedBox, textTexture } from '@core/geometry.js';
import { material, noOutline } from '@core/materials.js';
import { part } from '@core/part.js';

// All dimensions in mm. Source per value: datasheet, listing or estimate. Visual only.

/** Translucent box with dashed edges for a part that is not designed yet. Bottom at y = 0. */
export function ghostBox(label, width, height, depth, color = 0xf2711c, { ref } = {}) {
  const group = part(label, { top: new THREE.Vector3(0, height, 0) }, { ref });
  const geometry = new THREE.BoxGeometry(width, height, depth);
  const shell = mesh(geometry, material(color, { opacity: 0.12 }), { edges: false });
  shell.position.y = height / 2;
  const lines = new THREE.LineSegments(new THREE.EdgesGeometry(geometry), noOutline(new THREE.LineDashedMaterial({ color, dashSize: 4, gapSize: 3 })));
  lines.computeLineDistances();
  lines.position.y = height / 2;
  lines.raycast = () => {};
  group.add(shell, lines);
  return group;
}

const LED_STRIP = {
  width: 8, // 2835 strip, 8 mm (listing)
  thickness: 1.2, // (estimate)
  ledPitch: 16.6, // 60 LEDs per metre (listing)
  ledSize: [3.5, 0.8, 2.8], // 2835 package (datasheet)
  resistorSize: [3.2, 0.55, 1.6], // 1206 resistor, one per 3 LEDs (datasheet, listing)
  cutPitch: 50, // 3 LEDs per cut segment at 12 V (listing)
};
const LED_OFF = new THREE.Color(0xf4efe0);
const LED_ON = new THREE.Color(0xffd36b);

/**
 * LED strip along local +x from x = 0, length in mm. Pin `lead` at x = 0.
 * `userData.setBrightness(0..1)` lights the LEDs.
 */
export function ledStrip(label, length, { ref } = {}) {
  const { width, thickness, ledPitch, ledSize, resistorSize, cutPitch } = LED_STRIP;
  const group = part(label, { lead: new THREE.Vector3(0, thickness / 2, 0) }, { ref });
  const tape = roundedBox(length, thickness, width, 0xf6f6f2, { radius: 0.3 });
  tape.position.set(length / 2, thickness / 2, 0);
  group.add(tape);
  const phosphor = new THREE.MeshBasicMaterial({ color: LED_OFF.clone() });
  noOutline(phosphor);
  const ledGeometry = new THREE.BoxGeometry(...ledSize);
  const lensGeometry = new THREE.BoxGeometry(ledSize[0] * 0.7, 0.05, ledSize[2] * 0.7);
  for (let x = ledPitch / 2; x < length; x += ledPitch) {
    const led = new THREE.Mesh(ledGeometry, material(0xf8f8f8, { kind: 'plastic' }));
    led.position.set(x, thickness + ledSize[1] / 2, 0);
    const lens = new THREE.Mesh(lensGeometry, phosphor);
    lens.position.set(x, thickness + ledSize[1] + 0.03, 0);
    lens.raycast = () => {};
    group.add(led, lens);
  }
  for (let x = ledPitch * 1.5 + 2; x < length - 4; x += ledPitch * 3) {
    const smd = box(...resistorSize, 0x1f2024, { edges: false });
    smd.position.set(x, thickness + resistorSize[1] / 2, 1.8);
    group.add(smd);
  }
  // Copper solder pads at every cut line, and the cut mark itself.
  for (let x = 0; x <= length; x += cutPitch) {
    for (const z of [-2, 2]) {
      const pad = box(2.2, 0.06, 1.6, 0xd39a4a, { edges: false, kind: 'metal' });
      pad.position.set(Math.min(Math.max(x, 1.2), length - 1.2), thickness + 0.03, z);
      group.add(pad);
    }
  }
  const marks = decal(textTexture((context, pixelWidth, pixelHeight) => {
    context.fillStyle = '#7a7d84';
    context.font = `600 ${pixelHeight * 0.5}px "Barlow Semi Condensed", sans-serif`;
    context.fillText('+12V', 6, pixelHeight * 0.62);
  }, 128, 32), 8, 2);
  marks.position.set(6.5, thickness + 0.04, -3.1);
  group.add(marks);
  group.userData.setBrightness = (value) => phosphor.color.copy(LED_OFF).lerp(LED_ON, Math.min(1, Math.max(0, value)));
  return group;
}

/** Wall adapter brick with a DC lead. Bottom at y = 0; pin `lead` at the cable end. */
export function supplyBrick(label, text = '12 V 1 A', { ref } = {}) {
  const size = [60, 32, 40]; // typical 12 V 1 A adapter (estimate)
  const group = part(label, { lead: new THREE.Vector3(size[0] / 2 + 4, 6, 0) }, { ref });
  const body = roundedBox(...size, 0x2b2d33, { radius: 3, kind: 'plastic' });
  body.position.y = size[1] / 2;
  const sticker = decal(textTexture((context, pixelWidth, pixelHeight) => {
    context.fillStyle = '#e8e8e8';
    context.font = `700 ${pixelHeight * 0.3}px "Barlow Semi Condensed", sans-serif`;
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.fillText(text, pixelWidth / 2, pixelHeight * 0.42);
    context.font = `500 ${pixelHeight * 0.13}px "Barlow Semi Condensed", sans-serif`;
    context.fillText('INPUT 100-240 V~  OUTPUT 12 V ⎓ 1 A', pixelWidth / 2, pixelHeight * 0.78);
  }, 256, 128), 36, 18);
  sticker.position.y = size[1] + 0.05;
  group.add(body, sticker);
  // Vent slots along the top edge.
  for (let index = 0; index < 6; index += 1) {
    const slot = box(1.2, 0.3, 14, 0x16171b, { edges: false });
    slot.position.set(-24 + index * 3, size[1] + 0.06, 0);
    group.add(slot);
  }
  // Strain relief where the DC cable leaves the brick.
  const relief = cylinder(2.4, 1.6, 6, 0x1f2024, 16, { kind: 'rubber' });
  relief.rotation.z = Math.PI / 2;
  relief.position.set(size[0] / 2 + 3, 6, 0);
  group.add(relief);
  return group;
}

/**
 * Stand-in for the real machine while no CAD model is loaded: a table top with a back panel.
 * Replace with the converted STEP model (tools/convert-step.mjs).
 */
export function machinePlaceholder(label) {
  const group = part(label);
  const top = roundedBox(400, 18, 260, 0xb08a5e, { radius: 2, kind: 'wood' });
  top.position.y = -9;
  const back = roundedBox(400, 220, 18, 0x9c7a52, { radius: 2, kind: 'wood' });
  back.position.set(0, 110, -139);
  group.add(top, back);
  return group;
}
