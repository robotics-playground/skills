// Gear train maths, pure. Stage ratios come from tooth counts; the model reads gear angles from here, so the
// gears in 3D turn exactly as fast as the numbers on the fact card say.

/** Pitch radius (mm) of a gear with `teeth` at `module`. */
export const pitchRadius = (module, teeth) => (module * teeth) / 2;

/** Centre distance (mm) of two meshing spur gears. */
export const centreDistance = (module, teethA, teethB) => (module * (teethA + teethB)) / 2;

/**
 * Stages from the motor pinion to the output gear: [{ name, driver, driven, teethIn, teethOut, ratio }].
 * teethIn = driver teeth, teethOut = driven teeth, ratio = teethOut / teethIn.
 */
export function gearStages(gears) {
  const stages = [];
  let driver = { id: 'motorPinion', teeth: gears.pinion.teeth };
  const driven = [...gears.compound.map((gear) => ({ id: gear.id, big: gear.big, small: gear.small })), { id: 'outputGear', big: gears.output.teeth }];
  for (const [index, gear] of driven.entries()) {
    stages.push({ name: `Stage ${index + 1}`, driver: driver.id, driven: gear.id, teethIn: driver.teeth, teethOut: gear.big, ratio: gear.big / driver.teeth });
    driver = { id: gear.id, teeth: gear.small };
  }
  return stages;
}

/** Overall reduction: product of the stage ratios. */
export const totalRatio = (gears) => gearStages(gears).reduce((product, stage) => product * stage.ratio, 1);

/** Output speed (°/s) for a motor speed (rpm) through `ratio`. */
export const outputSpeed = (motorRpm, ratio) => (motorRpm * 6) / ratio;

/** Seconds to turn the output 60° at full motor speed (the datasheet speed figure). */
export const secondsPer60 = (motorRpm, ratio) => 60 / outputSpeed(motorRpm, ratio);

/**
 * Angle (degrees) of every gear for an output angle. Each mesh reverses the direction and multiplies the
 * angle by the stage ratio, walking back from the output to the motor. Returns { outputGear, gear3, ..., motorPinion }.
 */
export function gearAngles(outputDegrees, gears) {
  const stages = gearStages(gears);
  const angles = { outputGear: outputDegrees };
  let angle = outputDegrees;
  for (let index = stages.length - 1; index >= 0; index -= 1) {
    angle = -angle * stages[index].ratio;
    angles[stages[index].driver] = angle;
  }
  return angles;
}

/**
 * Plan positions [x, z] of the three axes: M (motor), O (output) from the layout, and A (the shared pin) at the
 * point that is one centre distance from both, on the +z side. Throws when the axes are too far apart.
 */
export function axisPositions(gears, layout) {
  const [mx, mz] = layout.motorAxis;
  const [ox, oz] = layout.outputAxis;
  const first = gears.compound[0];
  const toPin = centreDistance(gears.module, gears.pinion.teeth, first.big);
  const toOutput = centreDistance(gears.module, first.small, gears.compound[1].big);
  const dx = ox - mx;
  const dz = oz - mz;
  const d = Math.hypot(dx, dz);
  if (d > toPin + toOutput || d < Math.abs(toPin - toOutput)) throw new Error('Gear axes cannot mesh: centre distances do not reach');
  const along = (toPin * toPin - toOutput * toOutput + d * d) / (2 * d);
  const height = Math.sqrt(Math.max(0, toPin * toPin - along * along));
  const ux = dx / d;
  const uz = dz / d;
  return {
    M: [mx, mz],
    O: [ox, oz],
    A: [mx + ux * along - uz * height, mz + uz * along + ux * height],
  };
}
