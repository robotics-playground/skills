// Wire helpers come from core; the net colours belong to this project.
export { arc, roundedPath, signalDots, sleeve, wire } from '@core/wires.js';

/** Net colours on the board. Keep them equal to the wire colours in the build docs where the docs set any. */
export const NET_COLORS = {
  '+12V': 0xc62828,
  GND: 0x2b2f36,
  PWM: 0xf08a24,
  LED: 0x3a77c9,
};
