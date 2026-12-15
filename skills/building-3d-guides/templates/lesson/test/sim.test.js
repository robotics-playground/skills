import { describe, expect, it } from 'vitest';
import { baseCurrent, channel, LED_FULL_AMPS, saturated, supplyCurrent, TRANSISTOR_MAX_AMPS } from '../src/sim/model.js';
import { validateSimulation } from '@core/simulation.js';
import { Simulation } from '../src/sim/simulation.js';

describe('channel model', () => {
  it('base current is (3.3 V - 0.7 V) / 470 ohm', () => {
    expect(baseCurrent()).toBeCloseTo(2.6 / 470, 6);
  });

  it('transistor stays saturated and inside its rating at full LED current', () => {
    expect(saturated(LED_FULL_AMPS)).toBe(true);
    expect(LED_FULL_AMPS).toBeLessThan(TRANSISTOR_MAX_AMPS);
  });

  it('LED current follows the duty', () => {
    expect(channel({ duty: 0.25 }).ledAmps).toBeCloseTo(0.25 * LED_FULL_AMPS, 9);
  });

  it('MCU off: pulldown keeps the LED off; without it the state is undefined', () => {
    expect(channel({ duty: 1, mcuPowered: false })).toMatchObject({ ledAmps: 0, floating: false });
    expect(channel({ duty: 1, mcuPowered: false, pulldownFitted: false }).floating).toBe(true);
  });

  it('supply current is the sum of the channels', () => {
    expect(supplyCurrent([channel({ duty: 1 }), channel({ duty: 0.5 })])).toBeCloseTo(1.5 * LED_FULL_AMPS, 9);
  });
});

describe('Simulation', () => {
  it('matches the core simulation interface', () => {
    expect(validateSimulation(new Simulation())).toEqual([]);
  });

  it('drives the LEDs only while the firmware runs', () => {
    const simulation = new Simulation();
    simulation.step(0.1);
    expect(simulation.state.channels[0].ledAmps).toBe(0);
    simulation.start();
    simulation.step(0.1);
    expect(simulation.state.channels[0].ledAmps).toBeCloseTo(0.5 * LED_FULL_AMPS, 9);
    simulation.toggles.find((toggle) => toggle.id === 'mcu').set(true);
    simulation.step(0.1);
    expect(simulation.state.channels[0].ledAmps).toBe(0);
  });
});
