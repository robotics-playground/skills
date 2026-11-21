# Architecture

Paths are relative to `template/`.

## Data flow

```
docs/bom.csv, docs/pinmap.csv
  └─> src/data/catalog.js ─┬─> src/ui/tables.js (Parts and Pinout tabs)
                           ├─> src/board/layout.js ─> src/board/router.js ─> src/three/boardModel.js
                           └─> src/sim/firmwareConfig.js ─> lesson.config (Try panel)
src/data/lessons.js ─> panel, callouts, try panel
src/three/scenes.js ─> src/three/stage.js
src/sim/simulation.js ─> scene updates (LEDs, signal dots) and the Try panel, every frame
docs/wiring.md ─> tests only (placement table, net table, firmware block)
```

## Module map

| Module | Job | Change per project |
|---|---|---|
| `src/data/guide.js` | Guide name, tagline, storage key, currency, doc list, open items | yes |
| `src/data/csv.js` | CSV parser (quotes, byte order mark) | no |
| `src/data/catalog.js` | Import the docs CSV files with `?raw` | paths only |
| `src/data/lessons.js` | Lesson objects | yes |
| `src/board/layout.js` | Layout table + `buildLayout(options)` (cached) | yes |
| `src/board/router.js` | Solder-side grid router | no |
| `src/sim/model.js` | Pure physics and control functions; constants with sources | yes |
| `src/sim/simulation.js` | Stateful simulation with the generic panel interface | yes |
| `src/sim/firmwareConfig.js` | Config text built from the pin map | yes |
| `src/three/stage.js` | Renderer, orthographic camera, OrbitControls (also under the board), WASD/QE keys, Flip, picking, thumbnails | no |
| `src/three/toon.js` | Toon materials, ink edges, decals, `part(label, pins)`, `pinWorld()` | no |
| `src/three/parts/*.js` | Procedural part models | add parts |
| `src/three/boardModel.js` | Board from the layout: parts, wires, solder joints, MCU module, silkscreen labels, X-ray | part types, labels |
| `src/three/sceneBuilder.js` | Scene assembly: anchors, per-frame updates, signal dots | no |
| `src/three/scenes.js` | One scene function per lesson id | yes |
| `src/three/machineModel.js`, `machineScene.js` | Real machine model + mounted parts | yes |
| `src/ui/*` | Callouts, tabs, try panel, pages, icons, schematics, progress | schematics, icons |
| `tools/convert-step.mjs` | STEP to GLB + mesh bounding boxes | no |
| `tools/export-artifact.mjs` | Prepare `dist/` for a Claude artifact | no |

## Lesson object

```js
{
  id: 'channel',                 // hash route #channel; also the scene name in scenes.js
  title: 'Drive one LED',        // lesson strip card
  heading: '...',                // panel heading
  intro: 'Text with **key words**.',
  terms: [['Term', 'One-sentence meaning.']],
  points: [{ icon: 'resistor', text: '...' }],
  steps: ['...'],                // optional, numbered
  warning: 'Unplug ... .',       // optional, word for word from the docs
  callouts: [{ icon, title, text, anchor: 'R1', at: [x %, y %] }],
  pins: { signals: ['PWM'] },    // filter on the pin map Signal column
  parts: ['R1', 'Q1'],           // BOM refs
  specs: [['Item', 'value with unit', 'source']],
  config,                        // generated text, never typed by hand
  readouts: ['status', 'led1'],  // keys of simulation.readouts
  schematic: 'channel',          // key in src/ui/schematics.js, or null
  xray: true,                    // optional: open the board see-through
}
```

## Scene content (returned by `SceneBuilder.build`)

`{ root, view: { target?, radius?, polar?, azimuth? }, anchor(name), animate(seconds), hasBoard, setXray(on) }`

`view.polar` and `view.azimuth` are in degrees. Defaults: polar 56°, azimuth −32°.

## Simulation interface (read by `src/ui/tryPanel.js`)

| Member | Shape |
|---|---|
| `state` | Plain object. Must have `running`; may have `mcuPowered` |
| `start()`, `stop()`, `step(seconds)`, `onEvent(listener)` | Lifecycle. Events come from `emit(text, kind)`, kind `info`, `warn` or `error` |
| `runLabels` | `[start label, stop label]` |
| `controls` | `[{ id, label, min, max, step, get(), set(value), format(value) }]` (sliders) |
| `toggles` | `[{ id, label, fault, get(), set(on) }]` (fault buttons) |
| `readouts` | `{ key: [LABEL, (state) => text] }`. Key `status` is always shown |
| `graph` | `{ minimum, maximum, unit, line(state), bar(state) 0..1, levels: [], barLabel }` |
| `logLine(state)` | Console line every 2 s while running |
