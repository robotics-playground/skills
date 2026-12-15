import { describe, expect, it } from 'vitest';
import {
  boxFaces, COS30, depthKey, exitPoint, fitViewBox, isoEllipse, polygonArea, project, sortByDepth, UNIT,
} from '../src/iso/projection.js';

describe('projection', () => {
  it('maps the three world axes to the iso directions', () => {
    expect(project([0, 0, 0])).toEqual([0, 0]);
    const [xx, xy] = project([1, 0, 0]);
    expect(xx).toBeCloseTo(COS30 * UNIT);
    expect(xy).toBeCloseTo(0.5 * UNIT);
    const [yx, yy] = project([0, 1, 0]);
    expect(yx).toBeCloseTo(-COS30 * UNIT);
    expect(yy).toBeCloseTo(0.5 * UNIT);
    expect(project([0, 0, 1])).toEqual([0, -UNIT]);
  });

  it('keeps one unit equally long along x, y and z on screen', () => {
    const length = ([x, y]) => Math.hypot(x, y);
    expect(length(project([1, 0, 0]))).toBeCloseTo(UNIT);
    expect(length(project([0, 1, 0]))).toBeCloseTo(UNIT);
    expect(length(project([0, 0, 1]))).toBeCloseTo(UNIT);
  });

  it('is linear: moving along x + y + z lands where the parts add up', () => {
    const [ax, ay] = project([2, 3, 1.5]);
    const [bx, by] = [project([2, 0, 0]), project([0, 3, 0]), project([0, 0, 1.5])]
      .reduce(([sx, sy], [x, y]) => [sx + x, sy + y], [0, 0]);
    expect(ax).toBeCloseTo(bx);
    expect(ay).toBeCloseTo(by);
  });

  it('gives a unit cube three faces of equal area, all wound the same way', () => {
    const faces = boxFaces({ x: 0, y: 0, z: 0, w: 1, d: 1, h: 1 });
    const areas = ['top', 'left', 'right'].map((face) => Math.abs(polygonArea(faces[face])));
    expect(areas[0]).toBeCloseTo(areas[1]);
    expect(areas[1]).toBeCloseTo(areas[2]);
    const signs = ['top', 'left', 'right'].map((face) => Math.sign(polygonArea(faces[face])));
    expect(new Set(signs).size).toBe(1);
    // Top face sits above the side faces on screen.
    const meanY = (points) => points.reduce((sum, [, y]) => sum + y, 0) / points.length;
    expect(meanY(faces.top)).toBeLessThan(meanY(faces.left));
    expect(meanY(faces.top)).toBeLessThan(meanY(faces.right));
  });

  it('projects a floor circle to an ellipse with axes r·√2·cos30 and r·√2·sin30', () => {
    const { rx, ry } = isoEllipse(1);
    expect(rx).toBeCloseTo(Math.SQRT2 * COS30 * UNIT);
    expect(ry).toBeCloseTo(Math.SQRT2 * 0.5 * UNIT);
    // A point of the circle at 45° lies on the vertical axis of that ellipse.
    const [px, py] = project([Math.SQRT1_2, Math.SQRT1_2, 0]);
    expect(px).toBeCloseTo(0);
    expect(py).toBeCloseTo(ry);
  });

  it('fits a padded view box', () => {
    expect(fitViewBox([[0, 0], [100, 50]], 10)).toEqual([-10, -10, 120, 70]);
  });

  it('finds where a segment leaves a footprint', () => {
    expect(exitPoint([1, 1], [5, 1], { x: 0, y: 0, w: 2, d: 2 })).toEqual([2, 1]);
    expect(exitPoint([1, 1], [5, 1], { x: 0, y: 0, w: 2, d: 2 }, 0.5)).toEqual([2.5, 1]);
    expect(exitPoint([1, 1], [1.5, 1], { x: 0, y: 0, w: 2, d: 2 })).toEqual([1, 1]);
  });
});

describe('depth sort', () => {
  const block = (id, x, y, z = 0) => ({ id, kind: 'block', x, y, z, w: 1, d: 1, h: 1 });

  it('draws far blocks first: smaller x + y is further away', () => {
    const order = sortByDepth([block('near', 3, 3), block('far', 0, 0), block('mid', 2, 0)]).map((item) => item.id);
    expect(order).toEqual(['far', 'mid', 'near']);
  });

  it('draws a stacked block after the one under it', () => {
    const order = sortByDepth([block('top', 0, 0, 1), block('bottom', 0, 0, 0)]).map((item) => item.id);
    expect(order).toEqual(['bottom', 'top']);
  });

  it('puts plates first, edges next, labels last, whatever their position', () => {
    const items = [
      { id: 'chip', kind: 'chip', x: -9, y: -9, z: 0, text: 'a' },
      block('cube', 0, 0),
      { id: 'edge', kind: 'edge', x: 5, y: 5, z: 0, x2: 6, y2: 6, z2: 0 },
      { id: 'plate', kind: 'plate', x: 9, y: 9, z: 0, w: 1, d: 1, h: 0.1 },
    ];
    expect(sortByDepth(items).map((item) => item.id)).toEqual(['plate', 'edge', 'cube', 'chip']);
  });

  it('keeps the original order on equal depth (stable)', () => {
    const order = sortByDepth([block('a', 1, 0), block('b', 0, 1)]).map((item) => item.id);
    expect(order).toEqual(['a', 'b']);
  });

  it('uses the middle of an edge as its depth', () => {
    expect(depthKey({ x: 0, y: 0, z: 0, x2: 2, y2: 4, z2: 0 })).toBe(3);
  });
});
