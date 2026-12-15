// Story text: one entry per scroll stop. Numbers come from servo.js (single source of truth); the text says what
// to look at. `labels` are part refs (PARTS keys) that get a name tag with a leader line at this stop.

import { GEARS, SERVO, SOURCES } from './servo.js';
import { gearStages, secondsPer60, totalRatio } from '../sim/gears.js';

const ratio = totalRatio(GEARS);
const stages = gearStages(GEARS);
const fact = (value, unit, label, source) => ({ value, unit, label, source: SOURCES[source] ?? source });

/** Ratio maths line: "50/10 × 48/12 × 45/15 × 50/10 = 300 : 1". */
export const RATIO_MATHS = `${stages.map((stage) => `${stage.teethOut}/${stage.teethIn}`).join(' × ')} = ${ratio} : 1`;

export const STOPS = [
  {
    id: 'outside',
    name: 'The servo',
    title: 'Inside a hobby servo',
    body: 'A hobby servo turns its output to the angle you ask for and holds it there. Everything that makes that work is packed into a plastic box the size of a matchbox. Scroll to take it apart.',
    fact: fact(SERVO.mass.value, 'g', 'total mass, cable included', 'datasheet'),
    labels: ['horn', 'grommet', 'labelDecal', 'wireSignal', 'connector'],
  },
  {
    id: 'case',
    name: 'The case',
    title: 'Three shells, four screws',
    body: 'The case is three plastic parts held together by four long screws from below. The top case carries the gears, the middle case carries the motor and the potentiometer, the bottom cover hides the control board.',
    fact: fact(SERVO.tabs.holeSpacing.value, 'mm', 'mounting hole spacing', 'listing'),
    labels: ['caseTop', 'caseMiddle', 'caseBottom', 'caseScrew', 'eyelet'],
  },
  {
    id: 'motor',
    name: 'DC motor',
    title: 'A small motor, very fast',
    body: 'A brushed DC motor does the work. Two ferrite magnets make a fixed field; the brushes and the commutator switch the current through three windings so the armature keeps turning.',
    fact: fact(SERVO.motor.noLoadRpm.value.toLocaleString('en-US'), 'rpm', 'motor speed with no load, at 4.8 V', 'estimate'),
    labels: ['motorCan', 'magnet', 'armature', 'commutator', 'brush', 'motorPinion'],
  },
  {
    id: 'gears',
    name: 'Gear train',
    title: 'Speed into torque',
    body: `Four gear stages slow the motor down and multiply its torque by the same factor. Small gear drives big gear, four times over: ${RATIO_MATHS}.`,
    fact: fact(ratio, ': 1', 'overall reduction, 4 stages', 'derived'),
    labels: ['motorPinion', 'gear1', 'gear2', 'gear3', 'outputGear', 'gearPin'],
  },
  {
    id: 'feedback',
    name: 'Feedback',
    title: 'The servo knows its angle',
    body: 'The output shaft also turns a potentiometer underneath. Its wiper slides along a resistive track, so the voltage it reads is a direct measure of the output angle.',
    fact: fact(SERVO.pot.resistance.value, 'kΩ', 'potentiometer track, linear', 'estimate'),
    labels: ['outputShaft', 'pot', 'potTrack', 'potWiper', 'outputBushing', 'outputSpline'],
  },
  {
    id: 'board',
    name: 'Control board',
    title: 'The brain under the floor',
    body: 'A small board times the incoming pulse, compares it with the potentiometer voltage and drives the motor through an H-bridge: four switches that can push current either way.',
    fact: fact(1000 / SERVO.pulse.frame.value, 'Hz', `one pulse every ${SERVO.pulse.frame.value} ms`, 'convention'),
    labels: ['pcb', 'controlIC', 'hBridge', 'capacitor', 'motorTerminal', 'traces'],
  },
  {
    id: 'loop',
    name: 'Control loop',
    title: 'Pulse in, angle out',
    body: 'The pulse width sets the target: 1000 µs is one end, 2000 µs the other. Error = target − measured angle; the bigger the error, the harder the motor drives. Move the slider.',
    fact: fact(SERVO.pulse.centre.value, 'µs', 'pulse width for the centre position', 'convention'),
    labels: ['horn', 'outputGear', 'pot', 'controlIC'],
    interactive: 'control',
  },
  {
    id: 'spec',
    name: 'Spec sheet',
    title: 'Back together',
    body: `Motor, ${stages.length} gear stages, a potentiometer and a tiny controller: a closed loop in a 40 mm box. At full speed it turns 60° in about ${secondsPer60(SERVO.motor.noLoadRpm.value, ratio).toFixed(2)} s.`,
    fact: fact(SERVO.torque.value, 'kg·cm', 'stall torque at 4.8 V', 'datasheet'),
    labels: [],
    spec: true,
  },
];
