import { readFileSync } from 'node:fs';
import { expect, it } from 'vitest';
import { firmwareConfig } from '../src/sim/firmwareConfig.js';

it('generated firmware snippet equals the block in docs/wiring.md', () => {
  const wiring = readFileSync(new URL('../docs/wiring.md', import.meta.url), 'utf8').replace(/\r\n/g, '\n');
  const block = wiring.split('## 4. Firmware')[1].split('```cpp\n')[1].split('```')[0].trim();
  expect(firmwareConfig()).toBe(block);
});
