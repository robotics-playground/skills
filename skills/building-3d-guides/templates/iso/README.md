# Iso shell: concept course drawn as isometric SVG

Step-by-step lessons for abstract topics (protocols, data structures, schedulers). No WebGL: every diagram is
an isometric SVG that animates between step states. Vite + vanilla JS. Shared modules come from core
(`@core/...`, see `../core/README.md` or `src/core/` in a scaffolded project); this shell uses only the core
modules without three.js.

The example course is "ROS 2 in Blocks" (ROS 2 Jazzy, rclpy): Nodes and Topics, Queue Depth and QoS, Services,
Actions, TF Tree, Executors. Replace it with your course.

## Quick start

```bash
npm install
npm test        # projection, depth sort, tween, lesson validity, URL round-trip, models
npm run dev     # http://localhost:5173
npm run build   # static site in dist/
npm run export-artifact   # prepare dist/ for a Claude artifact
```

## What the user can do

| Action | How |
|---|---|
| Step through a lesson | stepper with named steps, Back / "Next: <step name>", `←` / `→`; the last step leads to the next lesson |
| Find a topic | search button, `⌘K` / `Ctrl+K` or `/`; arrows + Enter |
| Read the code | dark code card; the lines the step talks about are lit and scrolled into view |
| Watch the state | live state card (queue contents, dropped count, chains, timings) from the same data as the diagram |
| Share a view | the address is `#/<lesson>/<step>` (step from 1) |
| Progress | a lesson is done when every step was seen; per-chapter counts and a total bar (saved in this browser) |
| Theme | light / dark toggle (saved); system setting by default |
| Phone (≤ 860 px) | course tree and step panel become drawers; bottom bar with back / step title / next |

## Files

| File | What |
|---|---|
| `src/iso/projection.js` | world (x, y, z) → screen, box faces, iso ellipse, footprint clipping, depth keys and sort (pure) |
| `src/iso/scene.js` | scene state → drawables; `lerpDrawables` for the tween (pure) |
| `src/iso/primitives.js` | SVG markup: block (top + two shaded faces, hatched face), plate/tile, token, queue slot, edge with arrow, stem, ring, chip, badge, grid |
| `src/iso/view.js` | `IsoView`: draws into one `<svg>`, fits the view box to all steps of a lesson, tweens with requestAnimationFrame (`@core/tween.js`, reduced motion → instant), `IsoView.icon(scene)` |
| `src/data/course.js` | chapters and lessons |
| `src/data/lessons/*.js` | one lesson each: code snippet, steps, icon scene |
| `src/data/models.js` | pure models the lessons read: QoS queue, executor timeline, TF chain, Fibonacci action |
| `src/data/validate.js` | `validateLesson(lesson)` → readable problems |
| `src/route.js` | `#/<lesson>/<step>` with `@core/routeHash.js` |
| `src/ui/*.js` | course tree, stepper + state card, Python highlighter + code card, search |
| `src/style.css` | tokens (names as in `core/src/themes.js`), layout, iso classes, drawers |

## Lesson data

```js
{
  id: 'qos', title: 'Queue Depth and QoS', summary: '…',
  code: { file: 'slow_listener.py', text: `…python…` },
  icon: scene,                          // small drawing for the lesson header
  steps: [{
    id: 'full', title: 'The queue is full', kind: 'CONCEPT' | 'STEP' | 'PROBLEM',
    text: ['paragraph', 'paragraph'], notice: 'optional NOTICE box',
    lines: [[12, 13]],                  // 1-based code line ranges to light (span(code, 'from text', 'to text'))
    state: { title: 'After 1 s', rows: [{ id, label, sub, value | chips: [...], tone: 'active' | 'warn' }] },
    scene: {                            // full state; same ids in two steps → the item slides / fades
      nodes:  [{ id, at: [x, y, z], size: [w, d, h], text, face: 'left' | 'top', flat, tone, hatch, ghost, badge, caption }],
      edges:  [{ id, from, to, offset, text, labelAt, dashed, ghost, stem }],
      tokens: [{ id, on: edgeId, t } | { id, onNode } | { id, at }],
      queues: [{ id, at, dir: 'x' | 'y' | [dx, dy], slots, items: [{ id }], text }],
      chips:  [{ id, anchor: nodeId | at, text, tone, dx, dy, leader }],
      highlight: [ids],                 // tone 'active' + hatching (+ ring for blocks)
    },
  }],
}
```

Axes: +x runs down-right on screen, +y down-left, +z up; a bigger x + y is nearer the viewer. Put a flow that
should read left → right along (+x, −y). Tones: `idle`, `active`, `warn`, `ok`, `ink`, `ghost`.
Build scenes as "base + changes" with `compose(base, { nodes, edges, tokens, chips, patch, remove, highlight })`.
Numbers shown in text, state card and diagram come from one model call (`src/data/models.js`), never typed twice.

## Adapt to your course

1. Course name, storage key, chapters: `src/data/course.js`.
2. One file per lesson in `src/data/lessons/`; 4–7 steps; run `npm test` until `validateLesson` is happy.
3. Put any number the lesson shows into a pure model and test it against an independent formula
   (see the QoS test in `test/lessons.test.js`).
4. Colours: the `:root` and `[data-mode='dark']` blocks of `src/style.css` (light / dark uses `data-mode`, so core `applyTheme`, which sets `data-theme`, does not clash).

## Themes from core

`core/src/themes.js` imports three.js, so this shell does not import it. The CSS variable names here are the
same as its `TOKEN_KEYS` (`--paper`, `--card`, `--ink`, `--accent`, `--accent-soft`, `--warn`, `--code-bg`, …,
`--font-head`, `--font`, `--font-mono`). To use a core theme: copy its `tokens` into the `:root` block (or
add `three` to this project and apply `themeCssVars(getTheme(id))` to `document.documentElement.style`).
The iso faces (`--face-top/left/right`, `--plate`) derive from `--card` and `--ink`, so they follow.
