// IsoView: draws scene states into one <svg> and tweens between them (requestAnimationFrame).
// Reduced motion → the new state appears at once.

import { tween } from '@core/tween.js';
import { drawablePoints, drawableSvg, gridSvg } from './primitives.js';
import { fitViewBox, sortByDepth } from './projection.js';
import { lerpDrawables, resolveScene } from './scene.js';

const NS = 'http://www.w3.org/2000/svg';
const HATCH_TONES = ['active', 'warn', 'ok', 'idle', 'ink'];

/** Markup of a full frame (depth sorted). Pure. */
export function frameSvg(drawables) {
  return sortByDepth(drawables).map(drawableSvg).join('');
}

/** View box that fits every state of a lesson, so the drawing does not jump between steps. Pure. */
export function lessonViewBox(scenes, pad = 28) {
  const points = scenes.flatMap((scene) => resolveScene(scene).flatMap(drawablePoints));
  return fitViewBox(points, pad);
}

export class IsoView {
  /** svg: an empty <svg> element. options.seconds: tween length. */
  constructor(svg, { seconds = 0.65 } = {}) {
    this.svg = svg;
    this.seconds = seconds;
    this.current = [];
    this.cancel = () => {};
    svg.setAttribute('preserveAspectRatio', 'xMidYMid meet');
    const patterns = HATCH_TONES.map((tone) => `<pattern id="iso-hatch-${tone}" class="hatch tone-${tone}" width="7" height="7" patternUnits="userSpaceOnUse" patternTransform="rotate(-35)"><rect width="7" height="7" class="hatch-bg"/><line x1="1.5" y1="0" x2="1.5" y2="7" class="hatch-line"/></pattern>`).join('');
    svg.innerHTML = `<defs>${patterns}</defs><g class="iso-grid-layer">${gridSvg(30)}</g><g class="iso-content"></g>`;
    this.content = svg.querySelector('.iso-content');
  }

  /** Fit the view box to all scenes of a lesson. */
  fit(scenes) {
    this.svg.setAttribute('viewBox', lessonViewBox(scenes).map((n) => Math.round(n)).join(' '));
  }

  /** Show a scene state; animate from the current drawing unless `instant`. Returns a promise for the end. */
  show(scene, { instant = false } = {}) {
    this.cancel();
    const target = resolveScene(scene);
    const from = this.current;
    if (instant || !from.length) {
      this.draw(target);
      return Promise.resolve();
    }
    return new Promise((resolve) => {
      this.cancel = tween(this.seconds, (t) => {
        this.draw(lerpDrawables(from, target, t), t >= 1 ? target : null);
        if (t >= 1) resolve();
      });
    });
  }

  draw(drawables, settled = drawables) {
    this.frame = drawables;
    if (settled) this.current = settled;
    else this.current = drawables.filter((item) => item.opacity > 0.01);
    this.content.innerHTML = frameSvg(drawables);
  }

  /** Small static drawing (lesson icon) of a scene into a new <svg>. */
  static icon(scene, className = 'iso-icon') {
    const svg = document.createElementNS(NS, 'svg');
    svg.setAttribute('class', className);
    svg.setAttribute('aria-hidden', 'true');
    svg.setAttribute('viewBox', lessonViewBox([scene], 6).map((n) => Math.round(n)).join(' '));
    svg.innerHTML = frameSvg(resolveScene(scene));
    return svg;
  }
}
