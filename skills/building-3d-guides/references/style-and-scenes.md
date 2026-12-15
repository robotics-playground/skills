# Visual style and scenes (lesson shell)

This page describes the lesson shell's default look (the "Ink toon" recipe) and its scene API. Other looks: `style-recipes.md`. How much detail a model needs: `detail-standard.md`. Set `look: 'physical'` in `src/data/guide.js` for the studio-material look.

## Look

- Orthographic camera, isometric start view (polar 56°, azimuth −32°), toon shading (`MeshToonMaterial` with a 3-step gradient).
- Ink outlines: `OutlineEffect` plus edge lines (`LineSegments2`) on hard edges. Ghost parts (not designed yet) have no outline: translucent shell with dashed edges (`ghostBox`).
- Page: warm paper background with a faint grid, navy ink text, one orange accent. Tokens at the top of `src/style.css`.
- Fonts bundled with `@fontsource` (no CDN): a semi-condensed face for headings and labels, a plain face for text, a monospace face for code and pins.
- Layout regions: left icon nav, brand header, top-right progress card, viewport with callouts, right panel with tabs (Overview, Pinout, Parts, Specs), Try-it panel, bottom lesson strip with thumbnails rendered at load.
- Copy the layout pattern of the reference sites only. Never copy their branding, art or credits.

## Part models

- One file per family in `src/three/parts/`. One parameter block per part at the top of the function.
- Every dimension in mm with a source comment: `// (datasheet)`, `// (listing)`, `// (estimate)`. Visual models only.
- Build a part with `part(label, pins)` from `@core/part.js`: `label` shows on hover; `pins` are named local points. `pinWorld(part, name)` gives the world point for wires, plugs and callout anchors.
- Hover label states reference, value and role: `R1 · 470 Ω base resistor`.
- A part whose colour changes at run time needs its own material (`uniqueToon`, or a `MeshBasicMaterial` for light).
- Use real colour codes: resistor bands, wire colours from the pin map, connector housings.

## Scenes

One function per lesson id in `src/three/scenes.js`. Build with `SceneBuilder`:

- `addBoard(options, position)` adds the routed board and registers every part ref as an anchor.
- `anchor(name, () => worldPoint)` for callouts. Resolved every frame, so moving parts work.
- `onUpdate((seconds, state) => …)` for parts driven by the simulation (LEDs, fans, heat colour).
- `boardDots(board, route, color, speed)` runs signal dots along a routed net; speed 0 hides them.
- `wire(points, color, radius, cornerRadius)` for cables. `cable.userData.curve.getLength()` gives the length in mm.

Rules:

- Partial boards for single-circuit lessons: `addBoard({ channels: [1], power: false })`. The tests route these too.
- Callout `at: [x %, y %]` places the card. Keep cards off the part they point at. Leaders are dashed elbows ending in a dot.
- Lead cables away from the parts they would hide. Use a steeper `view.polar` (about 40°) on a crowded board, so no part hides behind a plug.

## Board views

- Wires are drawn on the solder side, under the board. The top view shows parts only.
- **X-ray** makes the board translucent (`setXray`). A lesson can open with `xray: true`.
- **Flip** mirrors the camera to the other side. Orbit can also go under the board (`maxPolarAngle = π − 0.25`).
- Solder joints under every pin, so the bottom view looks like a real board.
