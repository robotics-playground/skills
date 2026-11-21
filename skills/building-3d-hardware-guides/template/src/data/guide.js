// Names and texts of this guide. Change them first when you start a new project.
export const GUIDE = {
  name: 'LED DIMMER', // shown as "LEARN <name>"
  tagline: 'PLAN · SOLDER · WIRE · RUN',
  category: 'LED DIMMER BUILD', // progress card
  facts: ['2 CHANNELS'], // short tags on the progress card
  logoIcon: 'chip', // key of src/ui/icons.js
  footer: ['Example', 'project'], // two short lines under the left navigation
  storageKey: 'led-dimmer-guide:done', // localStorage key for lessons marked done
  currency: { code: 'USD', locale: 'en-US' },
  docs: ['docs/wiring.md', 'docs/bom.csv', 'docs/pinmap.csv'],
  // Facts the guide shows but nobody has checked on the real parts yet.
  openItems: [
    'LED strip current: 80 mA is an estimate; measure it',
    'MCU module outline and pin order: check the real module',
    'Case: not designed',
  ],
};
