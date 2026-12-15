import * as THREE from 'three';
import { box, cylinder, decal, roundedBox, textTexture } from '@core/geometry.js';
import { glow, uniqueMaterial } from '@core/materials.js';
import { part } from '@core/part.js';
import { HEADER_PITCH } from './components.js';

const BOARD_THICKNESS = 1.6; // FR4 (datasheet, typical)
const PIXELS_PER_MM = 8;
const XRAY_OPACITY = 0.28;
const GOLD = 0xd8b45a;

/**
 * Perfboard, top surface at local y = 0, centred on the origin. `mountHoles`: [[x, z], ...] local mm, drawn
 * as bigger plated holes. `setXray(on)` makes the board see-through so the solder-side wiring shows from above.
 */
export function perfboard(label, length = 150, width = 90, { ref = 'PCB', mountHoles = [] } = {}) {
  const group = part(label, {}, { ref });
  const board = uniqueMaterial(0x2f7d4f, { kind: 'pcb' });
  const slab = roundedBox(length, BOARD_THICKNESS, width, board, { radius: 0.5 });
  slab.position.y = -BOARD_THICKNESS / 2;
  group.add(slab);
  const texture = textTexture((context, pixelWidth, pixelHeight) => {
    const pitch = HEADER_PITCH * PIXELS_PER_MM;
    const pad = (x, y, outer, inner) => {
      context.fillStyle = '#c9a36b';
      context.beginPath();
      context.arc(x, y, outer * PIXELS_PER_MM, 0, Math.PI * 2);
      context.fill();
      context.fillStyle = '#1d3a2a';
      context.beginPath();
      context.arc(x, y, inner * PIXELS_PER_MM, 0, Math.PI * 2);
      context.fill();
    };
    for (let x = pitch / 2; x < pixelWidth; x += pitch) {
      for (let y = pitch / 2; y < pixelHeight; y += pitch) pad(x, y, 0.85, 0.45);
    }
    // Mounting holes: 2.2 mm drill, wide copper ring (docs/wiring.md 2).
    for (const [x, z] of mountHoles) pad((x + length / 2) * PIXELS_PER_MM, (z + width / 2) * PIXELS_PER_MM, 1.9, 1.1);
  }, Math.round(length * PIXELS_PER_MM), Math.round(width * PIXELS_PER_MM));
  const surface = decal(texture, length, width);
  surface.position.y = 0.02;
  // Same pad grid on the solder side, seen when the board is viewed from below.
  const solderSide = decal(texture, length, width);
  solderSide.rotation.x = Math.PI / 2;
  solderSide.position.y = -BOARD_THICKNESS - 0.02;
  group.add(surface, solderSide);
  group.userData.setXray = (on) => {
    board.transparent = on;
    board.opacity = on ? XRAY_OPACITY : 1;
    board.depthWrite = !on;
    board.needsUpdate = true;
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
  usb: [9.0, 3.2, 7.4], // USB-C receptacle 8.94 x 3.26 mm (datasheet), depth 7.35 mm (datasheet)
  chip: 6, // QFN 6 x 6 mm (estimate)
  crystal: [3.2, 0.8, 2.5], // 3225 crystal (datasheet)
  smd: [1.6, 0.55, 0.8], // 0603 capacitor (datasheet)
  button: 3.5, // 3.5 x 3.5 mm tactile switch (listing)
};

function silkscreen(name, length, width, count) {
  return decal(textTexture((context, pixelWidth, pixelHeight) => {
    context.fillStyle = '#e8e8e8';
    context.strokeStyle = '#e8e8e8';
    context.lineWidth = 3;
    context.font = `600 ${pixelHeight * 0.13}px "Barlow Semi Condensed", sans-serif`;
    context.textAlign = 'center';
    context.fillText(name, pixelWidth * 0.62, pixelHeight * 0.18);
    // Chip outline with pin-1 dot.
    context.strokeRect(pixelWidth * 0.55, pixelHeight * 0.26, pixelWidth * 0.22, pixelHeight * 0.36);
    context.beginPath();
    context.arc(pixelWidth * 0.53, pixelHeight * 0.24, 4, 0, Math.PI * 2);
    context.fill();
    context.font = `600 ${pixelHeight * 0.09}px "Barlow Semi Condensed", sans-serif`;
    context.fillText('RST', pixelWidth * 0.88, pixelHeight * 0.6);
    for (let pin = 1; pin <= count; pin += 1) {
      context.fillText(String(pin), pixelWidth * ((pin - (count + 1) / 2) * HEADER_PITCH + length / 2) / length, pixelHeight * 0.74);
    }
  }, length * 16, width * 16), length, width);
}

/**
 * Generic MCU module on one 1x10 male header. Board bottom at local y = 0 (male pins go below).
 * Pins `1`..`10` along local x; anchors usb, chip, led.
 */
export function mcuModule(label, { name = 'MCU', ref = 'U1' } = {}) {
  const { length, width, pins: count, standoff, usb: usbSize, chip: chipSize, crystal, smd, button } = MCU_MODULE;
  const headerZ = width / 2 - HEADER_PITCH;
  const top = BOARD_THICKNESS;
  const pins = {};
  for (let pin = 1; pin <= count; pin += 1) pins[pin] = new THREE.Vector3((pin - (count + 1) / 2) * HEADER_PITCH, 0, headerZ);
  const anchors = {
    usb: new THREE.Vector3(-length / 2 + 2, 3.2, -3),
    chip: new THREE.Vector3(4, 2.6, -3),
    led: new THREE.Vector3(10, 2.2, -6),
  };
  const group = part(label, { ...pins, ...anchors }, { ref });

  const pcb = roundedBox(length, BOARD_THICKNESS, width, 0x17191e, { radius: 0.4, kind: 'pcb' });
  pcb.position.y = BOARD_THICKNESS / 2;
  const silk = silkscreen(name, length, width, count);
  silk.position.y = top + 0.02;
  group.add(pcb, silk);

  const usb = roundedBox(...usbSize, 0xcfd4db, { radius: 1.2, kind: 'metal' });
  usb.position.set(-length / 2 + usbSize[2] / 2 - 1, top + usbSize[1] / 2, -3);
  usb.rotation.y = Math.PI / 2;
  const usbMouth = roundedBox(0.4, usbSize[1] * 0.55, usbSize[0] * 0.75, 0x1a1c20, { radius: 0.15, edges: false });
  usbMouth.position.set(-length / 2 - 0.85, top + usbSize[1] / 2, -3);
  const chip = roundedBox(chipSize, 0.9, chipSize, 0x2b2d33, { radius: 0.15, kind: 'matte' });
  chip.position.set(4, top + 0.45, -3);
  const dot = cylinder(0.35, 0.35, 0.05, 0x55585f, 12, { edges: false });
  dot.position.set(4 - chipSize / 2 + 0.9, top + 0.92, -3 - chipSize / 2 + 0.9);
  const crystalCan = roundedBox(...crystal, 0xc9ced6, { radius: 0.2, kind: 'metal' });
  crystalCan.position.set(10, top + crystal[1] / 2, 0.5);
  group.add(usb, usbMouth, chip, dot, crystalCan);
  // Decoupling capacitors around the chip.
  for (const [x, z, turn] of [[-0.5, -3, Math.PI / 2], [8.5, -3, Math.PI / 2], [4, -7.2, 0], [4, 1.2, 0]]) {
    const cap = box(...smd, 0xb5895a, { edges: false, kind: 'ceramic' });
    cap.position.set(x, top + smd[1] / 2, z);
    cap.rotation.y = turn;
    group.add(cap);
  }
  const switchBase = box(button, 1.0, button, 0xc9ced6, { kind: 'metal' });
  switchBase.position.set(11, top + 0.5, -5.5);
  const switchCap = cylinder(0.9, 0.9, 0.6, 0x1f2024, 16);
  switchCap.position.set(11, top + 1.3, -5.5);
  const led = box(1.6, 0.6, 0.8, glow(0xff4b3a), { edges: false });
  led.position.set(10, top + 0.3, -6 - button / 2 - 1);
  group.add(switchBase, switchCap, led);

  for (const position of Object.values(pins)) {
    const pinTop = box(0.64, 1.6, 0.64, GOLD, { edges: false, kind: 'gold' });
    pinTop.position.set(position.x, top + 0.8, position.z);
    const pinBottom = box(0.64, 6, 0.64, GOLD, { edges: false, kind: 'gold' });
    pinBottom.position.set(position.x, -standoff - 3, position.z);
    const solder = cylinder(0.7, 0.45, 0.6, 0xc9ced6, 10, { edges: false, kind: 'metal' });
    solder.position.set(position.x, top + 0.3, position.z);
    group.add(pinTop, pinBottom, solder);
  }
  const spacer = roundedBox(count * HEADER_PITCH, standoff, HEADER_PITCH, 0x1f2024, { radius: 0.2 });
  spacer.position.set(0, -standoff / 2, headerZ);
  group.add(spacer);
  return group;
}
