import { pinRows } from '../data/catalog.js';
import { PWM_FREQUENCY_HZ } from './model.js';

/** Firmware snippet built from the pin map. A test compares it with the block in docs/wiring.md. */
export function firmwareConfig(rows = pinRows) {
  const pwm = rows.filter((row) => row.Signal === 'PWM').sort((first, second) => Number(first.Channel) - Number(second.Channel));
  const numbers = pwm.map((row) => Number(row['MCU pin'].replace('GPIO', '')));
  const names = pwm.map((row) => `channel ${row.Channel} = ${row['MCU pin']}`).join(', ');
  return [
    '// Generated from docs/pinmap.csv: one PWM pin per LED channel.',
    `const uint8_t LED_PINS[] = {${numbers.join(', ')}}; // ${names}`,
    `const uint32_t PWM_FREQUENCY_HZ = ${PWM_FREQUENCY_HZ};`,
  ].join('\n');
}
