import * as THREE from 'three';
import { box, decal, glow, part, textTexture, uniqueToon } from '../toon.js';
import { HEADER_PITCH } from './components.js';

const BOARD_THICKNESS = 1.6; // FR4 (datasheet, typical)
const PIXELS_PER_MM = 8;

const XRAY_OPACITY = 0.28;

/**
 * Perfboard, top surface at local y = 0, centred on the origin. 
 * `setXray(on)` makes the board see-through so the solder-side wiring shows from above.
 */
export function perfboard(label, length = 150, width = 90) {
  const group = part(label);
  const material = uniqueToon(0x2f7d4f);
  const slab = box(length, BOARD_THICKNESS, width, material);
  slab.position.y = -BOARD_THICKNESS / 2;
  group.add(slab);
  const texture = textTexture((context, pixelWidth, pixelHeight) => {
    const pitch = HEADER_PITCH * PIXELS_PER_MM;
    for (let x = pitch / 2; x < pixelWidth; x += pitch) {
      for (let y = pitch / 2; y < pixelHeight; y += pitch) {
        context.fillStyle = '#c9a36b';
        context.beginPath();
        context.arc(x, y, 0.85 * PIXELS_PER_MM, 0, Math.PI * 2);
        context.fill();
        context.fillStyle = '#1d3a2a';
        context.beginPath();
        context.arc(x, y, 0.45 * PIXELS_PER_MM, 0, Math.PI * 2);
        context.fill();
      }
    }
  }, Math.round(length * PIXELS_PER_MM), Math.round(width * PIXELS_PER_MM));
  const surface = decal(texture, length, width);
  surface.position.y = 0.02;
  // Same pad grid on the solder side, seen when the board is viewed from below.
  const solderSide = decal(texture, length, width);
  solderSide.rotation.x = Math.PI / 2;
  solderSide.position.y = -BOARD_THICKNESS - 0.02;
  group.add(surface, solderSide);
  group.userData.setXray = (on) => {
    material.transparent = on;
    material.opacity = on ? XRAY_OPACITY : 1;
    material.depthWrite = !on;
    material.needsUpdate = true;
    surface.material.opacity = on ? 0.45 : 1;
    solderSide.material.opacity = on ? 0.45 : 1;
    slab.castShadow = !on;
  };
  return group;
}

export const MCU_MODULE = {
  length: 30, // example module outline (estimate); use the real module drawing
  width: 18,
  pins: 10, // one 1x10 header along the front edge; the module body reaches back over the board edge
  standoff: 2.5, // plastic spacer of the male header (datasheet, typical)
};

/**
 * Generic MCU module on one 1x10 male header. Board bottom at local y = 0 (male pins go below).
 * Pins `1`..`10` along local x; anchors usb, chip, led.
 */
export function mcuModule(label, { name = 'MCU' } = {}) {
  const { length, width, pins: count, standoff } = MCU_MODULE;
  const headerZ = width / 2 - HEADER_PITCH;
  const pins = {};
  for (let pin = 1; pin <= count; pin += 1) pins[pin] = new THREE.Vector3((pin - (count + 1) / 2) * HEADER_PITCH, 0, headerZ);
  const anchors = {
    usb: new THREE.Vector3(-length / 2 + 2, 3.2, -3),
    chip: new THREE.Vector3(4, 2.6, -3),
    led: new THREE.Vector3(10, 2.2, -6),
  };
  const group = part(label, { ...pins, ...anchors });

  const pcb = box(length, BOARD_THICKNESS, width, 0x17191e);
  pcb.position.y = BOARD_THICKNESS / 2;
  const silk = decal(textTexture((context, pixelWidth, pixelHeight) => {
    context.fillStyle = '#e8e8e8';
    context.font = `600 ${pixelHeight * 0.16}px "Barlow Semi Condensed", sans-serif`;
    context.textAlign = 'center';
    context.fillText(name, pixelWidth * 0.62, pixelHeight * 0.3);
    for (let pin = 1; pin <= count; pin += 1) {
      context.font = `600 ${pixelHeight * 0.1}px "Barlow Semi Condensed", sans-serif`;
      context.fillText(String(pin), pixelWidth * ((pin - (count + 1) / 2) * HEADER_PITCH + length / 2) / length, pixelHeight * 0.72);
    }
  }, length * 16, width * 16), length, width);
  silk.position.y = BOARD_THICKNESS + 0.02;
  group.add(pcb, silk);

  const usb = box(7.4, 3.2, 9.0, 0xcfd4db);
  usb.position.set(-length / 2 + 3.5, BOARD_THICKNESS + 1.6, -3);
  usb.rotation.y = Math.PI / 2;
  const chip = box(6, 0.9, 6, 0x2b2d33);
  chip.position.set(4, BOARD_THICKNESS + 0.45, -3);
  chip.rotation.y = Math.PI / 4;
  const led = box(1.6, 0.6, 0.8, glow(0xff4b3a), { edges: false });
  led.position.set(10, BOARD_THICKNESS + 0.3, -6);
  group.add(usb, chip, led);

  for (const position of Object.values(pins)) {
    const pinTop = box(0.64, 1.6, 0.64, 0xd8b45a, { edges: false });
    pinTop.position.set(position.x, BOARD_THICKNESS + 0.8, position.z);
    const pinBottom = box(0.64, 6, 0.64, 0xd8b45a, { edges: false });
    pinBottom.position.set(position.x, -standoff - 3, position.z);
    group.add(pinTop, pinBottom);
  }
  const spacer = box(count * HEADER_PITCH, standoff, HEADER_PITCH, 0x1f2024);
  spacer.position.set(0, -standoff / 2, headerZ);
  group.add(spacer);
  return group;
}
