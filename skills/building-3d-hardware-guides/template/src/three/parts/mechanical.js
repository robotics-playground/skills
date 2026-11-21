import * as THREE from 'three';
import { box, decal, mesh, noOutline, part, textTexture, toon } from '../toon.js';

// All dimensions in mm. Source per value: datasheet, listing or estimate. Visual only.

/** Translucent box with dashed edges for a part that is not designed yet. Bottom at y = 0. */
export function ghostBox(label, width, height, depth, color = 0xf2711c) {
  const group = part(label, { top: new THREE.Vector3(0, height, 0) });
  const geometry = new THREE.BoxGeometry(width, height, depth);
  const shell = mesh(geometry, toon(color, { opacity: 0.12 }), { edges: false });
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
};
const LED_OFF = new THREE.Color(0xf4efe0);
const LED_ON = new THREE.Color(0xffd36b);

/**
 * LED strip along local +x from x = 0, length in mm. Pin `lead` at x = 0.
 * `userData.setBrightness(0..1)` lights the LEDs.
 */
export function ledStrip(label, length) {
  const { width, thickness, ledPitch, ledSize } = LED_STRIP;
  const group = part(label, { lead: new THREE.Vector3(0, thickness / 2, 0) });
  const tape = box(length, thickness, width, 0xf6f6f2);
  tape.position.set(length / 2, thickness / 2, 0);
  group.add(tape);
  const material = new THREE.MeshBasicMaterial({ color: LED_OFF.clone() });
  noOutline(material);
  for (let x = ledPitch / 2; x < length; x += ledPitch) {
    const led = new THREE.Mesh(new THREE.BoxGeometry(...ledSize), material);
    led.position.set(x, thickness + ledSize[1] / 2, 0);
    led.raycast = () => {};
    group.add(led);
  }
  group.userData.setBrightness = (value) => material.color.copy(LED_OFF).lerp(LED_ON, Math.min(1, Math.max(0, value)));
  return group;
}

/** Wall adapter brick with a DC lead. Bottom at y = 0; pin `lead` at the cable end. */
export function supplyBrick(label, text = '12 V 1 A') {
  const size = [60, 32, 40]; // typical 12 V 1 A adapter (estimate)
  const group = part(label, { lead: new THREE.Vector3(size[0] / 2 + 4, 6, 0) });
  const body = box(...size, 0x2b2d33);
  body.position.y = size[1] / 2;
  const sticker = decal(textTexture((context, pixelWidth, pixelHeight) => {
    context.fillStyle = '#e8e8e8';
    context.font = `700 ${pixelHeight * 0.3}px "Barlow Semi Condensed", sans-serif`;
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.fillText(text, pixelWidth / 2, pixelHeight / 2);
  }, 256, 128), 36, 18);
  sticker.position.y = size[1] + 0.05;
  group.add(body, sticker);
  return group;
}

/**
 * Stand-in for the real machine while no CAD model is loaded: a table top with a back panel.
 * Replace with the converted STEP model (tools/convert-step.mjs).
 */
export function machinePlaceholder(label) {
  const group = part(label);
  const top = box(400, 18, 260, 0xb08a5e);
  top.position.y = -9;
  const back = box(400, 220, 18, 0x9c7a52);
  back.position.set(0, 110, -139);
  group.add(top, back);
  return group;
}
