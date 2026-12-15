import { describe, expect, it } from 'vitest';
import { edgeEnds, lerpDrawables, resolveScene } from '../src/iso/scene.js';
import { drawableSvg, esc } from '../src/iso/primitives.js';
import { frameSvg } from '../src/iso/view.js';

const scene = {
  nodes: [
    { id: 'a', at: [0, 0], size: [2, 2, 1] },
    { id: 'b', at: [6, 0], size: [2, 2, 1] },
  ],
  edges: [{ id: 'ab', from: 'a', to: 'b' }],
  tokens: [{ id: 'm', on: 'ab', t: 0.5 }],
};

describe('scene', () => {
  it('clips edges to the node footprints', () => {
    const ends = edgeEnds({ x: 0, y: 0, z: 0, w: 2, d: 2, h: 1 }, { x: 6, y: 0, z: 0, w: 2, d: 2, h: 1 }, { margin: 0 });
    expect(ends).toEqual({ x: 2, y: 1, x2: 6, y2: 1 });
  });

  it('places a token on its edge at t', () => {
    const token = resolveScene(scene).find((item) => item.id === 'm');
    expect(token.x + token.w / 2).toBeCloseTo(4);
    expect(token.y + token.d / 2).toBeCloseTo(1);
  });

  it('marks highlighted nodes active, hatched and ringed', () => {
    const drawn = resolveScene({ ...scene, highlight: ['a'] });
    const a = drawn.find((item) => item.id === 'a');
    expect(a.tone).toBe('active');
    expect(a.hatch).toBe(true);
    expect(drawn.some((item) => item.id === 'a:ring')).toBe(true);
  });

  it('tweens shared items and fades new and old ones', () => {
    const from = resolveScene(scene);
    const to = resolveScene({ ...scene, tokens: [{ id: 'm', on: 'ab', t: 1 }, { id: 'n', at: [0, 4, 0] }], edges: scene.edges });
    const half = lerpDrawables(from, to, 0.5);
    const m0 = from.find((item) => item.id === 'm');
    const m1 = to.find((item) => item.id === 'm');
    expect(half.find((item) => item.id === 'm').x).toBeCloseTo((m0.x + m1.x) / 2);
    expect(half.find((item) => item.id === 'n').opacity).toBeCloseTo(0.5);
    const gone = lerpDrawables(to, from, 0.25).find((item) => item.id === 'n');
    expect(gone.opacity).toBeCloseTo(0.75);
    expect(lerpDrawables(from, to, 1)).toBe(to);
  });

  it('escapes text in markup', () => {
    expect(esc('<a & "b">')).toBe('&lt;a &amp; &quot;b&quot;&gt;');
    const svg = drawableSvg({ id: 'c', kind: 'chip', x: 0, y: 0, z: 0, text: '<x>', opacity: 1 });
    expect(svg).toContain('&lt;x&gt;');
    expect(frameSvg(resolveScene(scene))).toContain('data-id="ab"');
  });
});
