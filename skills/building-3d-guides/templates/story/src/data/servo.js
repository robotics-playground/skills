// Product data of the example: a standard-size hobby servo ("SV-3003", an original example design).
// Outside numbers follow the public Futaba S3003 datasheet, the classic standard-size servo; inside numbers are
// estimates or decisions of this example (the maker does not publish them). Every number carries its source.
// Units: mm, g, µs, degrees, rpm. Axes of the model: x along the case length (+x = output end), y up (case bottom
// at y = 0), z across the case (+z = label side, the front the story looks at).

/** Where a number comes from. Shown on fact cards and the spec sheet. */
export const SOURCES = {
  datasheet: 'Futaba S3003 datasheet',
  listing: 'standard-servo shop listings',
  convention: 'RC servo PWM convention',
  estimate: 'estimate for this example',
  decided: 'design choice of this example',
  derived: 'computed from the numbers above',
};

const v = (value, unit, source, note) => ({ value, unit, source, ...(note ? { note } : {}) });

export const SERVO = {
  name: 'SV-3003',
  kind: 'Standard-size analog hobby servo',
  body: { length: v(40.4, 'mm', 'datasheet'), height: v(36.0, 'mm', 'datasheet'), width: v(19.8, 'mm', 'datasheet') },
  mass: v(37.2, 'g', 'datasheet'),
  voltage: v('4.8–6.0', 'V', 'datasheet'),
  torque: v(3.2, 'kg·cm', 'datasheet', 'at 4.8 V; 4.1 kg·cm at 6 V'),
  speed: v(0.23, 's/60°', 'datasheet', 'at 4.8 V, no load; 0.19 s/60° at 6 V'),
  tabs: { length: v(54.4, 'mm', 'listing'), holeSpacing: v(48.4, 'mm', 'listing'), holeRow: v(10, 'mm', 'listing'), thickness: v(2.5, 'mm', 'estimate') },
  spline: v(25, 'teeth', 'listing', 'Futaba-style 25T output spline'),
  cable: { length: v(300, 'mm', 'listing'), gauge: v(26, 'AWG', 'listing') },
  pulse: {
    min: v(1000, 'µs', 'convention'),
    centre: v(1500, 'µs', 'convention'),
    max: v(2000, 'µs', 'convention'),
    frame: v(20, 'ms', 'convention', '50 Hz pulse train'),
    deadband: v(4, 'µs', 'estimate'),
  },
  travel: v(60, '°', 'estimate', '±60° from 1000 to 2000 µs; varies per model'),
  motor: {
    noLoadRpm: v(13000, 'rpm', 'estimate', 'at 4.8 V'),
    poles: v(3, 'poles', 'estimate'),
    can: { diameter: v(13, 'mm', 'estimate'), length: v(17.5, 'mm', 'estimate') },
  },
  pot: { resistance: v(5, 'kΩ', 'estimate'), electricalTravel: v(270, '°', 'estimate') },
  gearRatio: v(300, ':1', 'decided'),
};

/**
 * Gear train: four stages, module 0.25 mm (decided). Compound gears ride on pin A (gear 1, gear 3) and on the
 * output axis O (gear 2 turns freely on the output shaft). Equal tooth sums (60) make every centre distance
 * 7.5 mm, so the three axes form one triangle.
 */
export const GEARS = {
  module: 0.25,
  faceWidth: 1.1,
  pinion: { teeth: 10, axis: 'M', layer: 0 },
  compound: [
    { id: 'gear1', big: 50, small: 12, axis: 'A', layers: [0, 1] },
    { id: 'gear2', big: 48, small: 15, axis: 'O', layers: [1, 2] },
    { id: 'gear3', big: 45, small: 10, axis: 'A', layers: [2, 3] },
  ],
  output: { teeth: 50, axis: 'O', layer: 3 },
};

/** Layout of the case and inner parts (mm). */
export const LAYOUT = {
  bottom: [0, 7], // bottom cover y range
  middle: [7, 28], // middle case y range
  top: [28, 36], // top cover y range
  wall: 1.2,
  tabY: [25.5, 28],
  motorAxis: [-6.25, 0], // M: x, z
  outputAxis: [8.25, 0], // O: x, z
  layerY: (layer) => 28.6 + layer * 1.35, // bottom face of a gear layer
  pcbY: 2.4,
  pot: { y: [14.5, 21.5], radius: 5.6 },
  motor: { y: [9, 26.5], capY: [6.6, 9] },
  bossTop: 38.2,
  splineTop: 40.4,
};

/**
 * Named parts. `ref` → { name, role, spec, material, source }. The model builds one object per entry (some
 * entries have several instances: four grommets, two magnets) and every entry appears in at least one stop.
 */
export const PARTS = {
  caseTop: { name: 'Top case', role: 'Holds the gear train and the output bushing', spec: 'PBT, 40.4 × 19.8 × 8 mm', material: 'plastic', source: 'datasheet' },
  caseMiddle: { name: 'Middle case', role: 'Holds motor and potentiometer; carries the mounting tabs', spec: 'PBT, 21 mm tall, 2.5 mm tabs', material: 'plastic', source: 'datasheet' },
  caseBottom: { name: 'Bottom cover', role: 'Closes the case under the control board', spec: 'PBT, 7 mm', material: 'plastic', source: 'estimate' },
  caseScrew: { name: 'Case screw', role: 'Four long screws clamp the three case parts', spec: 'M2 × 34 pan head, steel', material: 'metal', source: 'estimate' },
  grommet: { name: 'Rubber grommet', role: 'Damps vibration between the servo and its mount', spec: 'Ø 6.5 mm flange, nitrile', material: 'rubber', source: 'listing' },
  eyelet: { name: 'Brass eyelet', role: 'Stops the mounting screw crushing the grommet', spec: 'Ø 3 mm bore, brass', material: 'gold', source: 'listing' },
  labelDecal: { name: 'Label', role: 'Model, voltage, torque and speed', spec: 'printed foil', material: 'paper', source: 'decided' },
  serialSticker: { name: 'Serial sticker', role: 'Batch number on the bottom cover', spec: 'printed foil', material: 'paper', source: 'decided' },
  outputBushing: { name: 'Output bushing', role: 'Brass sleeve the output shaft turns in', spec: 'Ø 6 × 3 mm, sintered brass', material: 'gold', source: 'estimate' },
  outputSpline: { name: 'Output spline', role: 'Splined shaft end that grips the horn', spec: '25 teeth, Ø 5.8 mm', material: 'metal', source: 'listing' },
  horn: { name: 'Servo horn', role: 'Arm that carries the motion to your linkage', spec: '4-arm cross horn, POM', material: 'plastic', source: 'listing' },
  hornScrew: { name: 'Horn screw', role: 'Holds the horn on the spline', spec: 'M2.5 × 6 pan head', material: 'metal', source: 'listing' },
  cableGland: { name: 'Cable grommet', role: 'Strain relief where the cable leaves the case', spec: 'rubber, 3-way', material: 'rubber', source: 'estimate' },
  wireGround: { name: 'Brown wire · ground', role: 'Battery minus', spec: '26 AWG, brown', material: 'plastic', source: 'listing' },
  wirePower: { name: 'Red wire · power', role: 'Battery plus, 4.8–6.0 V', spec: '26 AWG, red', material: 'plastic', source: 'listing' },
  wireSignal: { name: 'Orange wire · signal', role: 'Carries the 50 Hz pulse train', spec: '26 AWG, orange', material: 'plastic', source: 'listing' },
  connector: { name: '3-pin connector', role: 'Plugs onto a receiver or controller header', spec: '2.54 mm pitch, female', material: 'plastic', source: 'listing' },
  motorCan: { name: 'Motor can', role: 'Steel housing; also the magnetic return path', spec: 'Ø 13 × 17.5 mm, steel', material: 'metal', source: 'estimate' },
  magnet: { name: 'Ferrite magnet', role: 'Two arc magnets make the fixed field', spec: 'ferrite arc, 2 per motor', material: 'ceramic', source: 'estimate' },
  armature: { name: 'Armature', role: 'Three copper windings on a laminated core; the part that spins', spec: '3 poles', material: 'copper', source: 'estimate' },
  commutator: { name: 'Commutator', role: 'Copper segments that swap the current between windings', spec: '3 segments', material: 'copper', source: 'estimate' },
  brush: { name: 'Brush', role: 'Spring contacts that feed current to the commutator', spec: 'precious-metal leaf, 2 per motor', material: 'gold', source: 'estimate' },
  motorEndCap: { name: 'Motor end cap', role: 'Holds the brushes and the motor terminals', spec: 'plastic', material: 'plastic', source: 'estimate' },
  motorPinion: { name: 'Motor pinion', role: 'First gear: 10 teeth on the motor shaft', spec: '10 T, module 0.25, brass', material: 'gold', source: 'decided' },
  gear1: { name: 'Gear 1 · 50/12', role: 'Stage 1 driven gear (×5) and stage 2 driver', spec: '50 T + 12 T, POM', material: 'plastic', source: 'decided' },
  gear2: { name: 'Gear 2 · 48/15', role: 'Stage 2 driven gear (×4) and stage 3 driver', spec: '48 T + 15 T, POM', material: 'plastic', source: 'decided' },
  gear3: { name: 'Gear 3 · 45/10', role: 'Stage 3 driven gear (×3) and stage 4 driver', spec: '45 T + 10 T, POM', material: 'plastic', source: 'decided' },
  outputGear: { name: 'Output gear · 50', role: 'Stage 4 driven gear (×5) on the output shaft', spec: '50 T, POM', material: 'plastic', source: 'decided' },
  gearPin: { name: 'Gear pin', role: 'Steel pin the compound gears 1 and 3 turn on', spec: 'Ø 1.5 mm, steel', material: 'metal', source: 'estimate' },
  outputShaft: { name: 'Output shaft', role: 'Joins the output gear, the spline and the potentiometer', spec: 'Ø 4 mm', material: 'metal', source: 'estimate' },
  pot: { name: 'Potentiometer', role: 'Turns with the output shaft; its voltage is the measured angle', spec: '5 kΩ linear', material: 'plastic', source: 'estimate' },
  potTrack: { name: 'Resistive track', role: 'Carbon ring the wiper slides on', spec: '270° electrical travel', material: 'matte', source: 'estimate' },
  potWiper: { name: 'Wiper', role: 'Contact that picks off a voltage along the track', spec: 'spring brass', material: 'gold', source: 'estimate' },
  pcb: { name: 'Control board', role: 'Reads the pulse and the pot, drives the motor', spec: 'FR-4, 0.8 mm', material: 'pcb', source: 'estimate' },
  controlIC: { name: 'Servo control IC', role: 'Measures pulse width, compares it with the pot, sets the motor drive', spec: 'SOP-16', material: 'plastic', source: 'estimate' },
  hBridge: { name: 'H-bridge transistors', role: 'Four switches that run the motor in both directions', spec: '2 × dual MOSFET, SOT-23-6', material: 'plastic', source: 'estimate' },
  resistor: { name: 'Resistors', role: 'Set the gain and the pulse-timing reference', spec: '0603 thick film', material: 'ceramic', source: 'estimate' },
  capacitor: { name: 'Capacitors', role: 'Smooth the supply when the motor starts', spec: '0805 MLCC', material: 'ceramic', source: 'estimate' },
  traces: { name: 'Copper traces', role: 'Connect the IC, transistors, pot and motor', spec: '35 µm copper', material: 'gold', source: 'estimate' },
  motorTerminal: { name: 'Motor terminals', role: 'Two tabs soldered straight to the board', spec: 'tin-plated brass', material: 'metal', source: 'estimate' },
};

/** Spec sheet rows for the last stop: [label, value, source key]. */
export const SPEC_SHEET = [
  ['Size', `${SERVO.body.length.value} × ${SERVO.body.width.value} × ${SERVO.body.height.value} mm`, 'datasheet'],
  ['Mass', `${SERVO.mass.value} g`, 'datasheet'],
  ['Supply', `${SERVO.voltage.value} V`, 'datasheet'],
  ['Torque', `${SERVO.torque.value} kg·cm @ 4.8 V`, 'datasheet'],
  ['Speed', `${SERVO.speed.value} s/60° @ 4.8 V`, 'datasheet'],
  ['Signal', `${SERVO.pulse.min.value}–${SERVO.pulse.max.value} µs, ${1000 / SERVO.pulse.frame.value} Hz`, 'convention'],
  ['Travel', `±${SERVO.travel.value}°`, 'estimate'],
  ['Gear ratio', `${SERVO.gearRatio.value} : 1, 4 stages`, 'decided'],
  ['Output', `${SERVO.spline.value}T spline`, 'listing'],
];
