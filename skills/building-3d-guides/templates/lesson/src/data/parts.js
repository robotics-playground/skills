import { partRows } from './catalog.js';

// Extra facts for the part card (click a part in 3D). Name, quantity and cost come from docs/bom.csv;
// add here what the BOM has no column for. specs = [item, value, source].
export const PART_INFO = {
  U1: { role: 'Runs the firmware and sends one PWM signal per LED channel.', specs: [['Logic level', '3.3 V', 'datasheet of a typical module'], ['PWM pins', 'GPIO3, GPIO4', 'docs/pinmap.csv'], ['Outline', '30 x 18 mm', 'estimate']] },
  J3: { role: 'Socket for the MCU module, so the module stays removable.', specs: [['Pitch', '2.54 mm', 'datasheet'], ['Height', '8.5 mm', 'datasheet, typical']] },
  R1: { role: 'Limits the base current of Q1.', specs: [['Value', '470 Ω, 5 %', 'BOM'], ['Bands', 'yellow violet brown gold', 'colour code'], ['Base current', '5.5 mA', 'calculated']] },
  R2: { role: 'Limits the base current of Q2.', specs: [['Value', '470 Ω, 5 %', 'BOM'], ['Bands', 'yellow violet brown gold', 'colour code']] },
  R3: { role: 'Holds the base of Q1 at GND while the MCU pin floats.', specs: [['Value', '10 kΩ, 5 %', 'BOM'], ['Bands', 'brown black orange gold', 'colour code']] },
  R4: { role: 'Holds the base of Q2 at GND while the MCU pin floats.', specs: [['Value', '10 kΩ, 5 %', 'BOM'], ['Bands', 'brown black orange gold', 'colour code']] },
  Q1: { role: 'Low-side switch for LED strip 1.', specs: [['Type', 'NPN, TO-92', 'datasheet'], ['I_C max', '200 mA', 'datasheet'], ['Pins', 'E, B, C (flat face right)', 'docs/wiring.md 2']] },
  Q2: { role: 'Low-side switch for LED strip 2.', specs: [['Type', 'NPN, TO-92', 'datasheet'], ['I_C max', '200 mA', 'datasheet']] },
  J1: { role: 'Plug for LED strip 1.', specs: [['Pin 1', '+12V, red wire', 'docs/pinmap.csv'], ['Pin 2', 'LED −, black wire', 'docs/pinmap.csv'], ['Pitch', '2.5 mm', 'datasheet']] },
  J2: { role: 'Plug for LED strip 2.', specs: [['Pin 1', '+12V, red wire', 'docs/pinmap.csv'], ['Pin 2', 'LED −, black wire', 'docs/pinmap.csv']] },
  J4: { role: '12 V input from the adapter.', specs: [['Pin 1', '+12V', 'docs/pinmap.csv'], ['Pin 2', 'GND', 'docs/pinmap.csv'], ['Pitch', '5.0 mm', 'listing']] },
  PCB: { role: 'Carries every part; wires run on the solder side.', specs: [['Size', '19 x 16 holes, 48.3 x 40.6 mm', 'docs/wiring.md 2'], ['Pitch', '2.54 mm', 'datasheet']] },
  H1: { role: 'Board foot. Keeps the solder side off the table.', specs: [['Thread', 'M2', 'BOM'], ['Standoff', '10 mm, hex 3.5 mm', 'listing'], ['Screw head', '4.0 mm pan head', 'ISO 7045']] },
  LED1: { role: 'Light of channel 1.', specs: [['Supply', '12 V', 'BOM'], ['Current', 'about 80 mA', 'estimate; measure'], ['Length', '20 cm', 'BOM']] },
  LED2: { role: 'Light of channel 2.', specs: [['Supply', '12 V', 'BOM'], ['Current', 'about 80 mA', 'estimate; measure'], ['Length', '20 cm', 'BOM']] },
  PS1: { role: 'Powers the LED strips through J4.', specs: [['Output', '12 V, 1 A', 'BOM'], ['Load', 'about 160 mA for two strips', 'estimate']] },
};
PART_INFO.H2 = PART_INFO.H1;
PART_INFO.H3 = PART_INFO.H1;

/** Scene group keys that stand for several BOM refs. */
export const GROUP_REFS = { mounts: ['H1', 'H2', 'H3'] };

/** BOM row whose Ref list contains `ref`, or undefined. */
export function bomRowFor(ref) {
  return partRows.find((row) => row.Ref.split(',').map((entry) => entry.trim()).includes(ref));
}

/** Everything the part card shows for a ref: { ref, name, role, specs, qty, cost, link } or null when unknown. */
export function partInfo(ref) {
  const row = bomRowFor(ref);
  const extra = PART_INFO[ref];
  if (!row && !extra) return null;
  return {
    ref,
    name: row?.Part ?? ref,
    role: extra?.role ?? row?.Notes ?? '',
    note: row?.Notes ?? '',
    specs: extra?.specs ?? [],
    qty: row?.Qty ?? '',
    cost: row?.['Unit cost'] ?? '',
    link: row?.Link ?? '',
  };
}

/** Normalised steps of a lesson: [{ text, parts, seconds }]. Plain strings become steps with no parts. */
export function lessonSteps(lesson) {
  return (lesson.steps ?? []).map((step) => (typeof step === 'string' ? { text: step, parts: [], seconds: 1.6 } : { seconds: 1.6, parts: [], ...step }));
}

/** First lesson and step that fit `ref` (directly or through a group key): { lessonIndex, stepIndex } or null. */
export function fittedIn(ref, lessons) {
  const matches = (keys) => keys.includes(ref) || keys.some((key) => GROUP_REFS[key]?.includes(ref));
  for (const [lessonIndex, lesson] of lessons.entries()) {
    const stepIndex = lessonSteps(lesson).findIndex((step) => matches(step.parts));
    if (stepIndex >= 0) return { lessonIndex, stepIndex };
  }
  return null;
}
