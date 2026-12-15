import { describe, expect, it } from 'vitest';
import { GEARS, LAYOUT, SERVO } from '../src/data/servo.js';
import { RATIO_MATHS } from '../src/data/story.js';
import { axisPositions, centreDistance, gearAngles, gearStages, pitchRadius, secondsPer60, totalRatio } from '../src/sim/gears.js';

describe('gear train', () => {
  it('has four stages whose ratio product equals the spec', () => {
    const stages = gearStages(GEARS);
    expect(stages).toHaveLength(4);
    expect(stages.map((stage) => stage.ratio)).toEqual([5, 4, 3, 5]);
    expect(totalRatio(GEARS)).toBe(SERVO.gearRatio.value);
    expect(RATIO_MATHS).toBe('50/10 × 48/12 × 45/15 × 50/10 = 300 : 1');
  });

  it('meshes: every centre distance equals the sum of the pitch radii', () => {
    const axes = axisPositions(GEARS, LAYOUT);
    const gap = (a, b) => Math.hypot(axes[a][0] - axes[b][0], axes[a][1] - axes[b][1]);
    const m = GEARS.module;
    expect(gap('M', 'A')).toBeCloseTo(centreDistance(m, 10, 50), 9);
    expect(gap('A', 'O')).toBeCloseTo(centreDistance(m, 12, 48), 9);
    expect(gap('A', 'O')).toBeCloseTo(centreDistance(m, 15, 45), 9);
    expect(gap('A', 'O')).toBeCloseTo(centreDistance(m, 10, 50), 9);
  });

  it('fits inside the case walls', () => {
    const axes = axisPositions(GEARS, LAYOUT);
    const innerX = SERVO.body.length.value / 2 - LAYOUT.wall;
    const innerZ = SERVO.body.width.value / 2 - LAYOUT.wall;
    const fits = ([x, z], teeth) => {
      const r = pitchRadius(GEARS.module, teeth) + GEARS.module; // tip radius
      expect(Math.abs(x) + r).toBeLessThan(innerX);
      expect(Math.abs(z) + r).toBeLessThan(innerZ);
    };
    fits(axes.A, 50);
    fits(axes.A, 45);
    fits(axes.O, 48);
    fits(axes.O, 50);
  });

  it('gear angles alternate direction and multiply by each ratio', () => {
    const angles = gearAngles(1, GEARS);
    expect(angles.outputGear).toBe(1);
    expect(angles.gear3).toBe(-5);
    expect(angles.gear2).toBe(15);
    expect(angles.gear1).toBe(-60);
    expect(angles.motorPinion).toBe(300);
  });

  it('motor speed and ratio give the datasheet speed within 5 %', () => {
    const seconds = secondsPer60(SERVO.motor.noLoadRpm.value, totalRatio(GEARS));
    expect(Math.abs(seconds - SERVO.speed.value) / SERVO.speed.value).toBeLessThan(0.05);
  });
});
