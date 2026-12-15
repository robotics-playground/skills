// Name tags in two tidy columns beside the object, each joined to its 3D point by a thin leader line.
// `layoutLeaders` is the pure layout (screen space); `LeaderLabels` drives DOM tags + an SVG layer from a Stage.

const SVG_NS = 'http://www.w3.org/2000/svg';

/**
 * Lay out tags for anchor points. Pure.
 * items: [{ id, x, y, width }] (anchor in px, tag width in px).
 * options: { center: { x, y } (splits left / right), bounds: { left, top, right, bottom }, offset = 64 (anchor to
 * column), rowHeight = 26 (min vertical gap between tag centres) }.
 * Returns [{ id, side, x, y, width, anchorX, anchorY, edgeX }]: tag box left `x`, vertical centre `y`, and the
 * column edge `edgeX` where the leader meets the tag.
 */
export function layoutLeaders(items, { center, bounds, offset = 64, rowHeight = 26 } = {}) {
  const box = bounds ?? { left: 0, top: 0, right: Infinity, bottom: Infinity };
  const middle = center ?? { x: (box.left + box.right) / 2, y: (box.top + box.bottom) / 2 };
  const result = [];
  for (const side of ['left', 'right']) {
    const group = items.filter((item) => (side === 'left' ? item.x < middle.x : item.x >= middle.x)).sort((a, b) => a.y - b.y);
    if (!group.length) continue;
    const widest = Math.max(...group.map((item) => item.width));
    let edgeX = side === 'left' ? Math.min(...group.map((item) => item.x)) - offset : Math.max(...group.map((item) => item.x)) + offset;
    // Keep the whole column inside the bounds.
    if (side === 'left') edgeX = Math.min(Math.max(edgeX, box.left + widest), box.right);
    else edgeX = Math.max(Math.min(edgeX, box.right - widest), box.left);
    // Push tags down so they never overlap, then pull the column up if it runs out of the bottom.
    const ys = [];
    for (const [index, item] of group.entries()) {
      const wanted = Math.max(item.y, box.top + rowHeight / 2);
      ys.push(index === 0 ? wanted : Math.max(wanted, ys[index - 1] + rowHeight));
    }
    const overflow = ys[ys.length - 1] - (box.bottom - rowHeight / 2);
    if (overflow > 0) {
      for (let index = ys.length - 1; index >= 0; index -= 1) {
        const limit = index === ys.length - 1 ? ys[index] - overflow : ys[index + 1] - rowHeight;
        ys[index] = Math.min(ys[index], limit);
      }
    }
    group.forEach((item, index) => {
      result.push({
        id: item.id, side, width: item.width, y: ys[index], anchorX: item.x, anchorY: item.y, edgeX,
        x: side === 'left' ? edgeX - item.width : edgeX,
      });
    });
  }
  return result;
}

/**
 * DOM leader labels over a Stage. `layer` is an absolutely positioned element over the canvas.
 * `set([{ id, text, point() -> Vector3 }])` shows tags; `update()` (every frame) projects and lays them out.
 * options: { offset, rowHeight, bounds() -> { left, top, right, bottom }, center() -> { x, y } }.
 */
export class LeaderLabels {
  constructor(layer, stage, options = {}) {
    this.layer = layer;
    this.stage = stage;
    this.options = options;
    this.svg = document.createElementNS(SVG_NS, 'svg');
    this.svg.setAttribute('class', 'leader-lines');
    this.layer.append(this.svg);
    this.items = [];
  }

  set(list) {
    for (const item of this.items) item.element.remove();
    this.svg.replaceChildren();
    this.items = list.map((entry) => {
      const element = document.createElement('div');
      element.className = 'leader-tag';
      element.textContent = entry.text;
      this.layer.append(element);
      const line = document.createElementNS(SVG_NS, 'polyline');
      const dot = document.createElementNS(SVG_NS, 'circle');
      dot.setAttribute('r', '3');
      this.svg.append(line, dot);
      return { ...entry, element, line, dot, width: 0 };
    });
  }

  update() {
    if (!this.items.length) return;
    const width = this.stage.width;
    const height = this.stage.height;
    const visible = [];
    for (const item of this.items) {
      const projected = this.stage.project(item.point());
      const inside = !projected.behind && projected.x > 0 && projected.x < width && projected.y > 0 && projected.y < height;
      item.element.hidden = !inside;
      item.line.style.display = inside ? '' : 'none';
      item.dot.style.display = inside ? '' : 'none';
      if (!inside) continue;
      item.width = item.element.offsetWidth || item.width;
      visible.push({ id: item.id, x: projected.x, y: projected.y, width: item.width });
    }
    const bounds = this.options.bounds?.() ?? { left: 8, top: 8, right: width - 8, bottom: height - 8 };
    const center = this.options.center?.() ?? { x: width / 2, y: height / 2 };
    const placed = layoutLeaders(visible, { bounds, center, offset: this.options.offset, rowHeight: this.options.rowHeight });
    for (const spot of placed) {
      const item = this.items.find((entry) => entry.id === spot.id);
      item.element.style.transform = `translate(${spot.x}px, ${spot.y}px) translateY(-50%)`;
      item.element.dataset.side = spot.side;
      item.line.setAttribute('points', `${spot.anchorX},${spot.anchorY} ${spot.edgeX + (spot.side === 'left' ? 6 : -6)},${spot.y} ${spot.edgeX},${spot.y}`);
      item.dot.setAttribute('cx', spot.anchorX);
      item.dot.setAttribute('cy', spot.anchorY);
    }
  }
}
