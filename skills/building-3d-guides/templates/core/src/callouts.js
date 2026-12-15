import { icon } from './icons.js';

const PALETTE = ['#f2711c', '#3a77c9', '#2f9e4f', '#8e5bd0', '#d23c3c', '#c08a00'];
const SVG_NS = 'http://www.w3.org/2000/svg';

/** Callout cards at fixed viewport slots, joined to 3D anchors by dashed elbow leaders. */
export class Callouts {
  constructor(viewport, cardLayer, leaderLayer, stage) {
    this.viewport = viewport;
    this.cardLayer = cardLayer;
    this.leaderLayer = leaderLayer;
    this.stage = stage;
    this.items = [];
  }

  show(lesson, content) {
    this.cardLayer.replaceChildren();
    this.leaderLayer.replaceChildren();
    this.items = lesson.callouts.map((callout, index) => {
      const color = callout.color ?? PALETTE[index % PALETTE.length];
      const card = document.createElement('div');
      card.className = 'callout';
      card.innerHTML = `${icon(callout.icon)}<div><h3>${callout.title}</h3><p>${callout.text}</p></div>`;
      this.cardLayer.append(card);
      const path = document.createElementNS(SVG_NS, 'path');
      path.setAttribute('stroke', color);
      const dot = document.createElementNS(SVG_NS, 'circle');
      dot.setAttribute('r', '4.5');
      dot.setAttribute('fill', color);
      dot.setAttribute('stroke', '#fffdf8');
      dot.setAttribute('stroke-width', '2');
      this.leaderLayer.append(path, dot);
      return { callout, card, path, dot, resolve: () => content.anchor(callout.anchor) };
    });
    this.layout();
  }

  setVisible(visible) {
    this.cardLayer.classList.toggle('hidden', !visible);
    this.leaderLayer.classList.toggle('hidden', !visible);
  }

  /** Place cards from their percent slots, clamped inside the viewport. */
  layout() {
    const width = this.viewport.clientWidth;
    const height = this.viewport.clientHeight;
    for (const item of this.items) {
      const cardWidth = item.card.offsetWidth;
      const cardHeight = item.card.offsetHeight;
      const left = Math.max(6, Math.min((item.callout.at[0] / 100) * width, width - cardWidth - 6));
      const top = Math.max(6, Math.min((item.callout.at[1] / 100) * height, height - cardHeight - 6));
      item.card.style.left = `${left}px`;
      item.card.style.top = `${top}px`;
      item.box = { left, top, right: left + cardWidth, bottom: top + cardHeight };
    }
  }

  /** Redraw leaders for the current camera. Call once per frame. */
  update() {
    for (const item of this.items) {
      if (!item.box) continue;
      const target = this.stage.project(item.resolve());
      const { left, top, right, bottom } = item.box;
      let start;
      let elbow;
      if (target.x < left || target.x > right) {
        start = { x: target.x < left ? left : right, y: Math.min(Math.max(target.y, top + 14), bottom - 14) };
        elbow = { x: target.x, y: start.y };
      } else {
        start = { x: Math.min(Math.max(target.x, left + 14), right - 14), y: target.y < top ? top : bottom };
        elbow = { x: start.x, y: target.y };
      }
      item.path.setAttribute('d', `M${start.x},${start.y} L${elbow.x},${elbow.y} L${target.x},${target.y}`);
      item.dot.setAttribute('cx', target.x);
      item.dot.setAttribute('cy', target.y);
    }
  }
}
