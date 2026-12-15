import { describe, expect, it } from 'vitest';
import { fitOrthoCamera, orthoCamera, orthoFrame } from '../src/orthoViews.js';

const box = { min: [-10, 0, -20], max: [10, 50, 20] }; // 20 wide (x), 50 tall (y), 40 deep (z)

describe('orthoViews', () => {
  it('front, side and top show the right box extents', () => {
    expect(orthoFrame(box, 'front')).toMatchObject({ width: 20, height: 50 });
    expect(orthoFrame(box, 'side')).toMatchObject({ width: 40, height: 50 });
    expect(orthoFrame(box, 'top')).toMatchObject({ width: 20, height: 40 });
  });

  it('frustum keeps the viewport aspect and contains the padded box', () => {
    const frame = orthoFrame(box, 'front', 2, 1.1);
    expect((frame.right - frame.left) / (frame.top - frame.bottom)).toBeCloseTo(2, 9);
    expect(frame.top).toBeCloseTo(27.5, 9);
    expect(frame.right).toBeGreaterThanOrEqual(11);
    expect(frame.center).toEqual([0, 25, 0]);
  });

  it('fitted camera looks at the box centre from the view direction', () => {
    const camera = orthoCamera('side');
    fitOrthoCamera(camera, box, 1);
    expect(camera.position.x).toBeGreaterThan(100);
    expect(camera.position.y).toBeCloseTo(25, 9);
    expect(() => orthoFrame(box, 'under')).toThrow();
  });
});
