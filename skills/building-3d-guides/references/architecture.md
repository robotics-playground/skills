# Architecture

Lesson shell (`templates/lesson`). Paths are relative to the shell. Shared modules are in `templates/core/src` and imported as `@core/...` (API: `templates/core/README.md`). World and tour shells: see their own `README.md`.

## Data flow

```
docs/bom.csv, docs/pinmap.csv
  └─> src/data/catalog.js ─┬─> src/ui/tables.js (Parts and Pinout tabs)
                           ├─> src/board/layout.js ─> src/board/router.js ─> src/three/boardModel.js
                           └─> src/sim/firmwareConfig.js ─> lesson.config (Try panel)
src/data/lessons.js ─> panel, callouts, try panel
src/three/scenes.js ─> @core/stage.js
src/sim/simulation.js ─> scene updates (LEDs, signal dots) and the Try panel, every frame
docs/wiring.md ─> tests only (placement table, net table, firmware block)
```

## Module map

| Module | Job | Change per project |
|---|---|---|
| `src/data/guide.js` | Guide name, tagline, storage key, look (`toon` / `physical`), camera, currency, doc list, open items | yes |
| `src/data/catalog.js` | Import the docs CSV files with `?raw` (parser: `@core/csv.js`) | paths only |
| `src/data/lessons.js` | Lesson objects | yes |
| `src/data/parts.js` | Part-card facts the BOM has no column for: role, specs with sources | yes |
| `src/board/layout.js` | Layout table + `buildLayout(options)` (cached) | yes |
| `src/board/router.js` | Solder-side grid router | no |
| `src/sim/model.js` | Pure physics and control functions; constants with sources | yes |
| `src/sim/simulation.js` | Stateful simulation on `@core/simulation.js` (generic panel interface) | yes |
| `src/sim/firmwareConfig.js` | Config text built from the pin map | yes |
| `src/three/parts/*.js` | Procedural part models (use `@core/geometry`, `materials`, `hardware`, `part`) | add parts |
| `src/three/boardModel.js` | Board from the layout: parts, wires, solder joints, standoffs, MCU module, silkscreen, X-ray | part types, labels |
| `src/three/lessonBuilder.js` | Core `SceneBuilder` + `addBoard`: registers parts as groups by BOM ref, explode vectors, anchors | no |
| `src/three/scenes.js` | One scene function per lesson id | yes |
| `src/three/machineModel.js`, `machineScene.js` | Real machine model + mounted parts | yes |
| `src/ui/*` | Panel tabs, try panel, tables, pages, schematics | schematics |
| `@core/stage.js` | Renderer, ortho or perspective camera, OrbitControls (also under the board), keys, Flip, picking, fly-to, thumbnails | no |
| `@core/selection.js`, `explode.js`, `playback.js`, `assembly.js`, `playbar.js` | Isolate on hover, brackets + tag, exploded view (E), step playback with fly-in | no |
| `@core/urlState.js`, `progress.js`, `quality.js` | `#lesson&step=3&explode=1`, saved progress, adaptive pixel ratio and `?low=1` | no |
| `tools/convert-step.mjs` | STEP to GLB + mesh bounding boxes | no |
| `tools/export-artifact.mjs` | Prepare `dist/` for a Claude artifact | no |

## Lesson object

```js
{
  id: 'channel',                 // hash route #channel&step=2; also the scene name in scenes.js
  title: 'Drive one LED',        // lesson strip card
  heading: '...',                // panel heading
  intro: 'Text with **key words**.',
  terms: [['Term', 'One-sentence meaning.']],
  points: [{ icon: 'resistor', text: '...' }],
  steps: [{ text: 'Solder **R1**.', parts: ['R1'] }], // playback: each step flies its parts in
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
