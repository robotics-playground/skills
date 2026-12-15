import { firmwareConfig } from '../sim/firmwareConfig.js';

// One object per lesson. Text rules (references/lesson-writing.md): intro of 2-3 short sentences,
// **key words** highlighted, 2-3 terms, short numbered steps, safety warnings word for word from the docs.
// callouts[].at = card position in % of the viewport; anchor = scene anchor name (src/three/scenes.js).
// pins.signals filters docs/pinmap.csv by its Signal column; parts lists BOM refs; specs = [item, value, source].
// steps[]: { text, parts: [scene group keys] }. Keys are BOM refs (R1, J3, LED1, PS1, H1) or the scene groups
// 'board', 'wires', 'mounts', 'labels', 'case', 'cables', 'machine' (src/three/*). Each step animates its parts in;
// a step with no parts is a check. Optional `seconds` per step (default 1.6 s at 1x).

const config = firmwareConfig();

export const lessons = [
  {
    id: 'system',
    title: 'Meet the system',
    heading: 'Two LED strips, one small board',
    intro: 'An **MCU module** sends a **PWM** signal for each strip. A **transistor** on the board switches the strip on and off very fast. Fast switching looks like a dimmer light.',
    terms: [
      ['PWM', 'Pulse width modulation: the pin switches on and off fast. The on part of each cycle is the duty.'],
      ['Duty', 'Percent of time the pin is on. 25 % duty = about 25 % brightness.'],
    ],
    points: [
      { icon: 'chip', text: '**MCU module** plugs into a socket, so you can remove it.' },
      { icon: 'bolt', text: '**12 V adapter** powers the strips through the screw terminal.' },
      { icon: 'plug', text: 'Each strip has its own **XH 2P plug** on the front edge.' },
    ],
    callouts: [
      { icon: 'chip', title: 'MCU module', text: 'Sends PWM on GPIO3 and GPIO4.', anchor: 'U1.chip', at: [4, 6] },
      { icon: 'bolt', title: '12 V adapter', text: 'Into J4, the screw terminal.', anchor: 'supply', at: [70, 6] },
      { icon: 'plug', title: 'LED strips', text: 'One plug per strip.', anchor: 'strip2', at: [70, 70] },
    ],
    steps: [
      { text: 'The **board** carries the channel parts and the sockets.', parts: ['board'] },
      { text: 'The **MCU module** plugs into **J3**.', parts: ['U1'] },
      { text: 'The **12 V adapter** goes into the screw terminal **J4**.', parts: ['PS1'] },
      { text: 'Each **LED strip** plugs into **J1** or **J2**.', parts: ['LED1', 'LED2'] },
    ],
    pins: { signals: ['PWM', 'GND', '+12V in'] },
    parts: ['U1', 'J3', 'J4', 'PCB', 'PS1', 'LED1', 'LED2'],
    specs: [
      ['Supply', '12 V, 1 A', 'BOM'],
      ['LED current', 'about 80 mA per strip', 'estimate'],
      ['PWM frequency', '1000 Hz', 'docs/wiring.md 4'],
    ],
    config,
    readouts: ['status', 'pin1', 'led1', 'led2', 'supply'],
    schematic: 'system',
  },
  {
    id: 'channel',
    title: 'Drive one LED',
    heading: 'One channel: resistor, transistor, plug',
    intro: 'The MCU pin cannot carry the LED current. It drives the **base** of the transistor through **R1**. The transistor then connects the LED **−** wire to GND.',
    terms: [
      ['Low-side switch', 'The switch sits between the load and GND. +12V stays on the load.'],
      ['Pulldown', 'Resistor from the base to GND. It keeps the LED off while the MCU is off or booting.'],
    ],
    points: [
      { icon: 'resistor', text: '**R1 470 Ω**: base current (3.3 V − 0.7 V) / 470 Ω = **5.5 mA**.' },
      { icon: 'transistor', text: '**Q1 2N3904**: switches up to 200 mA. The strip takes about 80 mA.' },
      { icon: 'resistor', text: '**R3 10 kΩ** pulldown: LED **off** when the pin floats.' },
    ],
    callouts: [
      { icon: 'resistor', title: 'R1 · 470 Ω', text: 'Base resistor.', anchor: 'R1', at: [4, 8] },
      { icon: 'transistor', title: 'Q1 · 2N3904', text: 'Flat face right.', anchor: 'Q1', at: [66, 6] },
      { icon: 'resistor', title: 'R3 · 10 kΩ', text: 'Base pulldown.', anchor: 'R3', at: [70, 40] },
      { icon: 'plug', title: 'J1 · XH 2P', text: 'Pin 1 +12V, pin 2 LED −.', anchor: 'plug1', at: [4, 66] },
    ],
    steps: [
      { text: '**R1** carries the PWM signal to the base.', parts: ['R1'] },
      { text: '**R3** pulls the base to GND.', parts: ['R3'] },
      { text: '**Q1** switches the LED **−** wire to GND.', parts: ['Q1'] },
      { text: '**J1** takes the strip plug; **J3** takes the MCU module.', parts: ['J1', 'J3'] },
      { text: 'Wires on the **solder side** join the parts.', parts: ['wires'] },
      { text: 'Plug in the **MCU module** and the **LED strip**.', parts: ['U1', 'LED1'] },
    ],
    pins: { signals: ['PWM', 'LED −', '+12V'] },
    parts: ['R1', 'Q1', 'R3', 'J1', 'J3', 'LED1'],
    specs: [
      ['Base current', '5.5 mA', 'calculated: (3.3 − 0.7) V / 470 Ω'],
      ['Q1 max current', '200 mA', 'datasheet'],
      ['LED current', 'about 80 mA', 'estimate'],
    ],
    config,
    readouts: ['status', 'pin1', 'base', 'led1'],
    schematic: 'channel',
  },
  {
    id: 'board',
    title: 'Build the board',
    heading: 'Solder the board, wires underneath',
    intro: 'All parts sit on the **top side**. All wires run on the **solder side**. Use **X-ray** or **Flip** to see them.',
    warning: 'Unplug the 12 V adapter before you solder or change a wire.',
    terms: [
      ['Rail', 'Long bare wire along a row that many parts connect to, for example GND.'],
      ['Continuity check', 'Multimeter beep test: is there a connection between two points?'],
    ],
    points: [
      { icon: 'ruler', text: 'Cut the perfboard to **19 x 16 holes**.' },
      { icon: 'xray', text: '**X-ray** shows the wiring through the board.' },
    ],
    steps: [
      { text: 'Solder the low parts first: **R1–R4**.', parts: ['R1', 'R2', 'R3', 'R4'] },
      { text: 'Solder **Q1** and **Q2**. Flat face to the right.', parts: ['Q1', 'Q2'] },
      { text: 'Solder **J1**, **J2**, **J3** and **J4**.', parts: ['J1', 'J2', 'J3', 'J4'] },
      { text: 'Lay the **GND** and **+12V** rails, then the signal wires.', parts: ['wires'] },
      { text: 'Check **continuity** of every net before power-up.', parts: [] },
      { text: 'Screw the three **M2 standoffs** into H1, H2 and H3.', parts: ['mounts'] },
      { text: 'Plug the **MCU module** into **J3**.', parts: ['U1'] },
    ],
    callouts: [
      { icon: 'chip', title: 'J3 socket', text: 'MCU module plugs in here.', anchor: 'J3', at: [4, 6] },
      { icon: 'bolt', title: 'J4 · 12 V in', text: '+12V right, GND left.', anchor: 'J4', at: [70, 6] },
      { icon: 'plug', title: 'J1, J2', text: 'LED plugs on the front edge.', anchor: 'J2', at: [70, 70] },
    ],
    pins: { signals: ['PWM', 'GND'] },
    parts: ['PCB', 'R1', 'R2', 'R3', 'R4', 'Q1', 'Q2', 'J1', 'J2', 'J3', 'J4', 'H1', 'U1'],
    specs: [
      ['Board', '19 x 16 holes, 48.3 x 40.6 mm', 'docs/wiring.md 2'],
      ['Mounting', '3 x M2 standoff, 10 mm', 'docs/wiring.md 2'],
      ['Hole pitch', '2.54 mm', 'datasheet'],
    ],
    config,
    readouts: ['status', 'led1', 'led2'],
    schematic: 'channel',
    xray: true,
    // Section view in themes that ask for one (cutaway-textbook): plane through the centre of these groups.
    section: { keys: ['J3', 'U1'], normal: [1, 0, 0] },
  },
  {
    id: 'machine',
    title: 'On the machine',
    heading: 'Box, strips and cables in place',
    intro: 'The box sits on the **table top**. The strips go on the **back panel**. Hover a **cable** to see its length.',
    terms: [
      ['Placeholder', 'Simple shape that stands in for the real machine until its CAD model is loaded.'],
    ],
    points: [
      { icon: 'box', text: 'Box about **64 x 22 x 56 mm** (estimate). Case not designed.' },
      { icon: 'cable', text: 'Cut each cable to the **route length + 10 cm**.' },
    ],
    callouts: [
      { icon: 'box', title: 'Controller box', text: 'On the table, near the back.', anchor: 'box', at: [4, 60] },
      { icon: 'cable', title: 'Cables', text: 'Up the back panel.', anchor: 'cables', at: [40, 74] },
      { icon: 'plug', title: 'LED strip 1', text: 'On the back panel.', anchor: 'strip1', at: [66, 8] },
    ],
    steps: [
      { text: 'The **controller box** sits on the table top, near the back.', parts: ['case', 'board'] },
      { text: 'Stick the **LED strips** to the back panel.', parts: ['LED1', 'LED2'] },
      { text: 'Run each **cable** up the back panel. Cut it to the route + 10 cm.', parts: ['cables'] },
    ],
    pins: { signals: ['LED −', '+12V'] },
    parts: ['LED1', 'LED2', 'PS1'],
    specs: [
      ['Box position', 'table top, back left', 'example'],
      ['Cable spare', '+ 10 cm', 'decided'],
    ],
    config,
    readouts: ['status', 'led1', 'led2', 'supply'],
    schematic: null,
  },
];
