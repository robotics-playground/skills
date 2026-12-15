// Pure functions of one LED channel: MCU pin, base resistor, NPN low-side switch, LED strip.
// Every constant carries its source. Keep this file free of state so tests can check each step.

export const SUPPLY_VOLTS = 12; // adapter (BOM)
export const MCU_VOLTS = 3.3; // MCU pin high level (datasheet of a typical 3.3 V module)
export const BASE_VOLTS = 0.7; // 2N3904 V_BE(on) (datasheet, typical)
export const BASE_RESISTOR_OHMS = 470; // R1, R2 (BOM)
export const LED_FULL_AMPS = 0.08; // 20 cm 12 V strip at 100 % (estimate; measure)
export const TRANSISTOR_MAX_AMPS = 0.2; // 2N3904 I_C max (datasheet)
// Base current x 20 must cover the LED current for a hard-on switch (rule of thumb, forced gain 10-20).
export const SATURATION_GAIN = 20;
export const PWM_FREQUENCY_HZ = 1000; // docs/wiring.md section 4

/** Base current in A while the MCU pin is high. */
export function baseCurrent() {
  return (MCU_VOLTS - BASE_VOLTS) / BASE_RESISTOR_OHMS;
}

/** True when the base current can hold the transistor fully on at this LED current. */
export function saturated(ledAmps) {
  return baseCurrent() * SATURATION_GAIN >= ledAmps;
}

/**
 * Channel result for a PWM duty (0..1).
 * mcuPowered false: pin floats. With the pulldown the transistor stays off; without it the LED state is undefined.
 */
export function channel({ duty, mcuPowered = true, running = true, pulldownFitted = true }) {
  if (!mcuPowered || !running) {
    if (pulldownFitted) return { pinDuty: 0, ledAmps: 0, brightness: 0, floating: false };
    return { pinDuty: 0, ledAmps: 0, brightness: 0.15, floating: true };
  }
  const ledAmps = duty * LED_FULL_AMPS;
  return { pinDuty: duty, ledAmps, brightness: duty, floating: false };
}

/** Total current from the 12 V adapter in A for all channels. */
export function supplyCurrent(channels) {
  return channels.reduce((total, entry) => total + entry.ledAmps, 0);
}
