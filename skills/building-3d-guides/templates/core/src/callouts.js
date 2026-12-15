import { icon } from './icons.js';

const PALETTE = ['#f2711c', '#3a77c9', '#2f9e4f', '#8e5bd0', '#d23c3c', '#c08a00'];
const SVG_NS = 'http://www.w3.org/2000/svg';

const overlaps = (a, b) => a.left < b.right && a.right > b.left && a.top < b.bottom && a.bottom > b.top;

/**
 * Move a card `{ left, top, width, height }` off every obstacle `{ left, top, right, bottom }` (viewport px):
 * above it when there is room, else to its left, else below. Pure. Returns `{ left, top }`.
 */
export function placeClear(card, obstacles, gap = 6) {
  let { left, top } = card;
  for (const obstacle of obstacles) {
    const box = { left, top, right: left + card.width, bottom: top + card.height };
    if (!overlaps(box, obstacle)) continue;
    if (obstacle.top - card.height - gap >= gap) top = obstacle.top - card.height - gap;
    else if (obstacle.left - card.width - gap >= gap) left = obstacle.left - card.width - gap;
    else top = obstacle.bottom + gap;
  }
  return { left, top };
}

/**
 * Callout cards at fixed viewport slots, joined to 3D anchors by dashed elbow leaders.
 * Callout: { icon, title, text, anchor: scene anchor name, at: [x %, y %] of the viewport, color? }.
 * viewport: element the cards are placed in; cardLayer: element for cards; leaderLayer: <svg> over the viewport.
 * options: { palette: leader colours, avoid: elements inside the viewport that cards must not cover (a minimap) }.
 */
export class Callouts {
  constructor(viewport, cardLayer, leaderLayer, stage, { palette = PALETTE, avoid = [] } = {}) {
    this.viewport = viewport;
    this.palette = palette;
    this.avoid = avoid;
    this.cardLayer = cardLayer;
    this.leaderLayer = leaderLayer;
    this.stage = stage;
    this.items = [];
  }

  /** Show callouts (a list, or an object with `callouts`) for a scene content with `anchor(name)`. */
  show(callouts, content) {
    const list = Array.isArray(callouts) ? callouts : callouts?.callouts ?? [];
    this.cardLayer.replaceChildren();
    this.leaderLayer.replaceChildren();
    this.items = list.map((callout, index) => {
      const color = callout.color ?? this.palette[index % this.palette.length];
      const card = document.createElement('div');
      card.className = 'callout';
      card.dataset.anchor = callout.anchor;
      card.innerHTML = `${icon(callout.icon)}<div><h3>${callout.title}</h3><p>${callout.text}</p></div>`;
      this.cardLayer.append(card);
      const path = document.createElementNS(SVG_NS, 'path');
      path.setAttribute('stroke', color);
      const dot = document.createElementNS(SVG_NS, 'circle');
      dot.setAttribute('r', '4.5');
      dot.setAttribute('fill', color);
      dot.style.stroke = 'var(--card, #fffdf8)';
      dot.setAttribute('stroke-width', '2');
      this.leaderLayer.append(path, dot);
      return { callout, card, path, dot, resolve: () => content.anchor(callout.anchor) };
    });
    this.layout();
  }

  /** Leader colours used by the next show() (themes). Callouts with their own `color` keep it. */
  setPalette(palette) {
    this.palette = palette?.length ? palette : PALETTE;
  }

  /** Mark the callouts whose anchor is in `anchors` (others plain). */
  highlight(anchors = []) {
    for (const item of this.items) item.card.classList.toggle('focus', anchors.includes(item.callout.anchor));
  }

  setVisible(visible) {
    this.cardLayer.classList.toggle('hidden', !visible);
    this.leaderLayer.classList.toggle('hidden', !visible);
  }

  /** Place cards from their percent slots, clamped inside the viewport. */
  layout() {
    const width = this.viewport.clientWidth;
    const height = this.viewport.clientHeight;
    const frame = this.viewport.getBoundingClientRect();
    // Visible obstacles only (a hidden or display:none element has no client rects).
    const obstacles = this.avoid.filter((element) => element && !element.hidden && element.getClientRects().length).map((element) => {
      const rect = element.getBoundingClientRect();
      return { left: rect.left - frame.left, top: rect.top - frame.top, right: rect.right - frame.left, bottom: rect.bottom - frame.top };
    });
    for (const item of this.items) {
      const cardWidth = item.card.offsetWidth;
      const cardHeight = item.card.offsetHeight;
      const slot = {
        left: Math.max(6, Math.min((item.callout.at[0] / 100) * width, width - cardWidth - 6)),
        top: Math.max(6, Math.min((item.callout.at[1] / 100) * height, height - cardHeight - 6)),
        width: cardWidth,
        height: cardHeight,
      };
      const { left, top } = placeClear(slot, obstacles);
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
