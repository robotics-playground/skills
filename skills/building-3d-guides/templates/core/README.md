# Core: shared modules of the 3D guide shells

Plain ES modules for three.js r187, no framework. Shells import them as `@core/<file>.js` (alias in the
shell's `vite.config.js`: `./src/core` in a scaffolded project, `../core/src` in this repository).
Every export has JSDoc in its file. Units: the shells use mm; nothing in core assumes a unit.

```bash
npm install && npm test   # unit tests of the pure logic (test/)
```

Rules for changes: keep modules small; put pure logic in exported functions and test it; no project text,
no project colours (shells own those); never import from a shell.

## Module map

| Module | Exports | Pure? |
|---|---|---|
| `stage.js` | `Stage`, `fitZoom`, `fitDistance` | helpers only |
| `themes.js` | `THEMES`, `applyTheme`, `getTheme`, `themeIds`, `readThemeParam`, `themeCssVars`, `cssVarName`, `fontStack`, `stageLookOptions`, `withThree`, `createFloor`, `valueNoise`, `contourSegments`, `DEFAULT_THEME`, `TOKEN_KEYS` | all but `applyTheme`, `createFloor` |
| `materials.js` | `setLook`, `getLook`, `material`, `toon`, `physical`, `uniqueMaterial`, `glow`, `noOutline`, `ghostMaterial`, `ghostColor`, `PHYSICAL_PRESETS`, `INK`, `edgeMaterial`, `setEdgeResolution` | `ghostColor` |
| `environment.js` | `applyRoomEnvironment`, `applyToneMapping`, `TONE_MAPPINGS` | no |
| `geometry.js` | `mesh`, `box`, `roundedBox`, `cylinder`, `sphere`, `lathe`, `extrude`, `cachedGeometry`, `textTexture`, `decal`, `silkLabel` | no |
| `part.js` | `part`, `pinWorld`, `topOf`, `findAncestor` | yes (three math) |
| `hardware.js` | `panScrew`, `standoff`, `hexNut`, `METRIC` | no |
| `wires.js` | `wire`, `roundedPath`, `signalDots`, `arc`, `sleeve` | `roundedPath`, `arc` |
| `sceneBuilder.js` | `SceneBuilder` | no |
| `motion.js` | `setOffset`, `clearOffsets`, `easeInOut`, `easeOutBack`, `clamp01` | yes |
| `explode.js` | `Exploder`, `radialVector`, `layerVectors` | vectors |
| `playback.js` | `Playback`, `stepPhase`, `SPEEDS` | yes (no DOM) |
| `assembly.js` | `Assembly` | yes (three objects) |
| `playbar.js` | `createPlaybar` | DOM |
| `selection.js` | `Selection`, `screenRect` | `screenRect` |
| `callouts.js` | `Callouts`, `placeClear` | `placeClear` |
| `urlState.js` | `parseHash`, `formatHash`, `readUrlState`, `writeUrlState`, `queryParam` | parse/format |
| `progress.js` | `ProgressStore`, `safeStorage` | yes (storage injectable) |
| `quality.js` | `AdaptiveQuality`, `attachQuality`, `lowQualityRequested`, `setLowQualityPreference` | `AdaptiveQuality` |
| `simulation.js` | `SimulationBase`, `slider`, `toggle`, `validateSimulation` | yes |
| `keys.js` | `bindKeys`, `isTyping` | DOM |
| `icons.js` | `icon`, `registerIcons`, `iconNames` | yes |
| `csv.js` | `parseCsv` | yes |
| `core.css` | styles for callouts, leaders, tooltip, `.sel-box` brackets + `.sel-tag`, `.playbar` | — |

## Scene content: the contract between scenes and the stage

`SceneBuilder.build(simulation, view, extra)` returns the object every shell passes around:

```js
{
  root,                         // THREE.Group
  view: { target?: [x,y,z], radius?, polar?: deg, azimuth?: deg },
  exploder,                     // Exploder (empty when nothing registered)
  anchor(name) -> Vector3,      // world point for callouts / labels; throws on unknown name
  hasAnchor(name) -> boolean,
  objects(key) -> Object3D[],   // groups by key: BOM ref, step key, sub-system name
  keys() -> string[],
  animate(seconds),             // exploder + per-frame updates with simulation.state
  ...extra                      // shell additions (lesson: hasBoard, setXray)
}
```

## stage.js

`new Stage(container, options)`: WebGL renderer, camera, OrbitControls, hemisphere + shadow sun, ground shadow,
resize, keyboard camera, picking, thumbnails. Starts its own animation loop.

| Option | Default | Meaning |
|---|---|---|
| `camera` | `'orthographic'` | or `'perspective'` (`fov`, default 35) |
| `look` | `getLook()` | `'toon'` adds the ink outline pass; `'physical'` adds RoomEnvironment + Neutral tone mapping |
| `outline`, `toneMapping`, `exposure`, `environment` | per look | override: `toneMapping: 'none'|'neutral'|'aces'|'agx'`, `environment`: intensity (0 = off) |
| `shadows`, `ground` | `true` | shadow map; shadow-catcher plane under the content |
| `mouse` | `'pan'` | left drag pans, right orbits (boards). `'orbit'`: left orbits, right pans (worlds, products) |
| `polar` | `[0.25, π-0.25]` | orbit limits (radians); default allows views from below |
| `view` | `{ polar: 56, azimuth: -32 }` | default angles (degrees) when the content gives none |
| `keys` | `{ rotateLeft: 'q', rotateRight: 'r', pan: true }` | `false` turns keyboard camera control off. `E` is left free for explode |
| `maxPixelRatio`, `lights` | `2`, per look | `lights: { hemisphere, sun }` intensities |

Methods: `setContent(content)`, `configureLook(options)` (themes: look, outline + `outlineColor`, tone mapping, environment,
light colours, `shadow: { radius, opacity }`), `setFloor(object | null)` (themes.js floors), `resetView()`, `rotate(±1)`, `flip()` (→ true when below), `zoomBy(f)`,
`flyTo(target, { radius, seconds })`, `flyToObject(object)`, `project(worldPoint) → { x, y, behind }`,
`hits(event, root?)`, `pick(event, test?)` (nearest labelled ancestor; skips hidden and ghosted meshes),
`onFrame(cb(seconds, rawSeconds)) → unsubscribe`, `thumbnail(content, w, h) → PNG data URL`,
`setPixelRatio(r)`, `setLowQuality(on)`, `render(scene?, camera?)`. Fields: `renderer`, `scene`, `camera`, `controls`.

```js
setLook('physical');                                   // before building parts
const stage = new Stage(element, { camera: 'perspective', mouse: 'orbit' });
stage.setContent(buildMyScene());
attachQuality(stage);                                  // adaptive pixel ratio, ?low=1
```

## materials.js, environment.js

- `setLook('toon' | 'physical', { physicalKinds })` once, before any part is built. `physicalKinds` (e.g. `['metal']`) stay
  physical in the toon look (toon + metal mix of the cutaway-textbook theme). `material(color, { kind = 'plastic', opacity, emissive })`
  returns a cached toon material in the toon look and the `kind` preset in the physical look.
- `PHYSICAL_PRESETS`: `plastic`, `matte`, `rubber` (sheen), `metal`, `gold`, `pcb`, `paint`, `ceramic`, `wood`,
  `acrylic` (transparent, clearcoat, envMapIntensity 1.8), `glass`.
- `toon(color, opts)` and `physical(kind, color, overrides)` force one look. `uniqueMaterial(color, { kind })` is not shared
  (for colours that change at run time). `glow(color)`: unlit (LEDs, dots).
- `ghostMaterial(source)`: translucent desaturated copy used by isolate; `ghostColor(hex)` is its pure colour rule.
- `applyRoomEnvironment(renderer, scene, { intensity = 0.75 })`, `applyToneMapping(renderer, 'neutral', exposure)`.
  Stage calls both for the physical look.

## geometry.js, part.js, hardware.js, wires.js

- `mesh(geometry, colorOrMaterial, { edges, threshold, kind })`: shadows on; ink crease edges by default only in the toon look.
- `box`, `roundedBox(w, h, d, color, { radius })` (bevelled), `cylinder`, `sphere`, `lathe(key, [[r, y], ...])`,
  `extrude(key, shape, depth, color, { bevel })`. Geometry is cached by parameters (`cachedGeometry(key, create)`).
- `textTexture(draw, w, h)`, `decal(texture, w, d)` (plane with +Y normal, not pickable), `silkLabel(text, w, d, color, font)`.
- `part(label, pins = {}, { ref })`: group with hover label, local pin table and optional BOM ref (part cards, isolate).
  `pinWorld(part, name)`, `topOf(object)`, `findAncestor(object, test)`.
- `panScrew(label, { size: 'M2'|'M2_5'|'M3', length })`, `standoff(label, { size, length })`, `hexNut(label, { size })`.
  Sizes in `METRIC` (ISO 7045 heads, ISO 4032 nuts, listing standoffs).
- `wire(points, color, radius, cornerRadius, { kind })` (curve on `userData.curve`), `signalDots(curve, color, count)` →
  `{ group, update(seconds, speed) }`, `roundedPath`, `arc(from, to, lift)`, `sleeve(from, to, radius)`.

## sceneBuilder.js

```js
const builder = new SceneBuilder();
const motor = builder.add(motorModel(), [0, 0, 0], Math.PI / 2);
builder.anchorTop('motor', motor);                       // callouts end here
builder.group('M1', motor);                              // lookup key for steps / isolate / cards
builder.explode(motor, [0, 20, 0]);                      // exploded view vector (parent-local)
builder.onUpdate((seconds, state) => { motor.rotation.y += state.rpm * seconds; });
builder.dots(curve, 0xf08a24, (state) => state.flow);
return builder.build(simulation, { radius: 80, polar: 50 });
```

Extend it per shell (`class LessonSceneBuilder extends SceneBuilder`) and pass extra fields through `build(sim, view, extra)`.

## Explode, playback, assembly, playbar

- `Exploder`: `add(object, vector)`, `set(on, { instant })`, `toggle() → exploded`, `exploded`, `size`, `update(seconds)`,
  `onChange(cb)`. Content builders register through `builder.explode()`; the content's `animate` runs `update`.
  Vectors: `radialVector(position, center, { distance, lift, flat })`, `layerVectors(count, gap, axis)`.
- `Playback({ durations: [s...], speed, autoAdvance })`: `play`, `pause`, `toggle`, `setSpeed(v)` (snaps to `SPEEDS` 0.5/1/2),
  `cycleSpeed`, `next`, `back`, `restart`, `seek(index, progress)`, `update(seconds)`, fields `index`, `progress`, `playing`,
  `speed`, `count`, `finished`. Events via `on(name, cb) → unsubscribe`: `change`, `step(index)`, `complete(index)`, `end`.
  `stepPhase(stepIndex, current, progress) → { state: 'done'|'active'|'pending', t }`.
- `Assembly(steps: Object3D[][], { lift, from })`: `apply(index, progress)` (earlier steps built, current flies in and settles,
  later hidden), `reset()`. Drive it from a Playback.
- `createPlaybar(container, playback, { label })`: restart · back · play/pause · speed · forward · step label + track.
- `motion.setOffset(object, key, vector)`: several movers (explode, assembly, your own) add offsets to one base position.

```js
const playback = new Playback({ durations: steps.map(() => 1.6) });
const assembly = new Assembly(steps.map((s) => s.keys.flatMap(content.objects)), { lift: 30 });
createPlaybar(element, playback);
playback.on('change', () => assembly.apply(playback.index, playback.progress));
stage.onFrame((seconds) => playback.update(seconds));
bindKeys({ ' ': () => playback.toggle(), e: () => content.exploder.toggle() });
```

## selection.js

`new Selection(stage, { overlay, tooltip, brackets = true, test, isolateOnSelect = false, label })`.
- Hover and click (a drag is not a click) on the canvas; `onHover(cb(object, event))`, `onSelect(cb(object | null))`.
- `select(object, { silent })` draws corner brackets + name tag in `overlay` (an absolutely positioned layer over the canvas).
- `isolate(objectOrList | null)`: every other mesh of the content becomes a ghost; ink edges and lines hide. `restore()`, `reset()`.
- `test(object)` picks which ancestor counts (default: has `userData.label`). The world shell can pass `(o) => o.userData.entityId`.

## callouts.js

`new Callouts(viewport, cardLayer, leaderSvg, stage, { palette, avoid })`: `setPalette(colours)` (themes); `avoid`: elements cards must not cover (a minimap; pure rule `placeClear`), `show(list | { callouts }, content)` with
`{ icon, title, text, anchor, at: [x%, y%], color? }`, `layout()` (on resize), `update()` (every frame), `highlight(anchors)`,
`setVisible(on)`.

## urlState.js, progress.js, quality.js

- Hash `#<primary>&key=value`: `parseHash(hash, schema)`, `formatHash(state, schema)`, `readUrlState(schema)`,
  `writeUrlState(state, schema, { replace = true })` (replaceState: no history spam, no hashchange loop). Schema:
  `{ key: { type: 'string'|'int'|'float'|'bool', default, primary? } }`. A plain old hash `#board` reads as the primary key.
  `queryParam(name)` for `?look=physical`, `?low=1`.
- `new ProgressStore(key, { storage })`: `has`, `set`, `toggle`, `count(ids?)`, `checklist(id) → { has, set, toggle, items, count }`,
  `clear`, `onChange`. Never throws when storage is blocked (keeps the state in memory); reads an old plain array as `done`.
- `attachQuality(stage, { low })` → `{ quality, low, setLow(on) }`: adaptive pixel ratio (`AdaptiveQuality`: drops ×0.75 after
  12 frames > 45 ms, min 0.5; rises after 240 fast frames) and low quality (no shadows, ratio 1) from `?low=1` or
  `setLowQualityPreference(true)`.

## simulation.js

`SimulationBase` gives `onEvent`, `emit(text, kind)`, `start`, `stop`, `status`, `logLine`, `step`. A simulation exposes
`state` (with `running`), `runLabels`, `controls` (`slider({...})`), `toggles` (`toggle({...})`), `readouts`
(`{ key: [LABEL, (state) => text] }`), `graph` (`{ minimum, maximum, unit, line(state), bar(state), levels, barLabel }`).
`validateSimulation(sim)` returns readable problems; shells test their simulation with it.

## keys.js, icons.js, csv.js

- `bindKeys({ e: fn, ' ': fn, arrowleft: fn, escape: fn })` → unbind. Ignores text fields and Ctrl/Cmd/Alt.
- `icon(name, size)` → inline SVG string; `registerIcons({ name: 'path data' })` for project icons.
- `parseCsv(text)` → rows keyed by header (RFC 4180 quotes, BOM).

## Added by world shell

Three small modules the world shell needed and other shells can use. Pure parts are tested in `world/test/`.

| Module | Exports | Pure? |
|---|---|---|
| `seededRandom.js` | `randomStep(seed) → [value, nextSeed]`, `drawRandom(holder, field = 'rng')`, `seedFrom(textOrNumber)`, `createRandom(seed)` | yes |
| `instancing.js` | `instanced(geometry, material, placements, { shadows, pickable, colors })`, `placementMatrix`, `setDensity(mesh, fraction)`, `setVisibleCount(mesh, n)` | no |
| `countUp.js` | `countUp(element, value, { format, seconds, empty })`, `tweenValue(from, to, t)` | `tweenValue` |

- `seededRandom.js`: mulberry32 with the generator state as a plain uint32 in your own state object, so a cloned state
  replays the same numbers (deterministic simulations, seeded prop placement).
- `instancing.js`: one `InstancedMesh` from `[{ position, rotationY | rotation, scale, color }]`; raycast off unless
  `pickable`. `setDensity` shows the first fraction (low quality: order placements by importance); `setVisibleCount`
  for stock that follows a number (totes on a shelf).
- `countUp.js`: KPI numbers count to a new value (ease-out cubic); repeated calls with the same value do nothing.

## Added by tour shell

Three modules for drawing-sheet tours (any shell can use them). Pure parts are tested in `test/renderModes.test.js`,
`test/cutaway.test.js`, `test/orthoViews.test.js`.

| Module | Exports | Pure? |
|---|---|---|
| `renderModes.js` | `RenderModes`, `RENDER_MODES`, `RENDER_ROLES`, `renderRole`, `edgesSkipped`, `nextMode`, `addHatch` | role helpers |
| `cutaway.js` | `Cutaway`, `sectionPlane`, `isCut` | plane helpers |
| `orthoViews.js` | `OrthoViews`, `ORTHO_DIRECTIONS`, `orthoFrame`, `orthoCamera`, `fitOrthoCamera` | `orthoFrame` |

- `new RenderModes(root, { paper, ink, accent, edgeThreshold, shadedEdges, xrayShell })`: `set('shaded'|'line'|'xray')`,
  `mode`, `refresh()` after adding meshes, `onChange(cb)`. Materials are swapped, never edited; shaded restores the
  originals. Line = paper Lambert with screen-space hatching (`addHatch`) + ink edges; x-ray = translucent paper shell,
  `inner` parts in the accent colour. Tag part groups with `userData.renderRole` (`shell` default, `inner`, `prop`,
  `keep`); `userData.noEdges` skips edges (cables, instanced pins). Unlit materials count as `keep`.
- `new Cutaway(renderer, { plane: sectionPlane(normal, offset), targets, capColor })`: `enable(on)`, `setTargets(list)`,
  `reapply()` after another module swapped materials. Clipped copies of the materials plus a back-face cap twin per
  closed mesh (hatched cut face); no stencil buffer needed, so it works with core Stage as is.
- `new OrthoViews(renderer, scene, { background, everyFrames })`: `addOrtho(name, canvas, direction)` (a name of
  `ORTHO_DIRECTIONS` or `{ dir, up }`), `add(name, canvas, camera, { onRender })` for any camera (wrist camera),
  `fit(box)`, `render()` from `stage.onFrame`. Renders into a corner of the stage canvas and copies it to each 2D
  canvas before the main frame; hidden canvases are skipped.
- Order when several modules swap materials: `selection.restore()` → `modes.set()` → `cutaway.reapply()` → isolate again.

## Themes (themes.js)

A theme is one look of a whole guide, as data. Seven ship: `ink-toon` (default), `workbench`, `cutaway-textbook`,
`themed-map` (wired in the lesson shell), `soft-toy`, `drawing-sheet`, `dark-lab`. The world shell offers soft-toy,
dark-lab, themed-map; the tour shell drawing-sheet, dark-lab, workbench (each shell adds fonts, a few token fixes and
its own 3D colours in `src/theme.js`). Recipes behind them: `references/style-recipes.md`.

| Field | Meaning |
|---|---|
| `tokens` | page colours and sizes, all keys of `TOKEN_KEYS`; `paperGrid` becomes `--paper-grid` (`cssVarName`) |
| `fonts` | `{ heading, body, mono }` family names; become `--font-head`, `--font`, `--font-mono`. Shells bundle the files (@fontsource) |
| `three` | `look` (`toon` / `physical`), `physicalKinds` (toon + metal mix), `toneMapping`, `exposure`, `environment`, `outline`, `ink` (edges and outline), `hemi`, `key`, `shadow: { radius, opacity }`, optional `capColor` (section caps), optional `modes: { paper, ink, accent, shadedInk }` (render-mode colours, `RenderModes.setColors`) |
| `floor` | `kind`: `paper` (no 3D floor, the page shows through), `mat` (cutting mat: grid, cm ruler, 45° guides), `grid` (mm grid, faded edge), `topo` (contours from seeded value noise + marching squares, optional pines and rocks), `plain` |
| `labels` | `chip` · `boxed-caps` · `tag`; set as `data-labels` on the root for the shell CSS |
| `callouts` | leader colours (`callouts.setPalette`) |
| `scene` | shell hints, e.g. `{ sections: true }`: open lessons that declare a section with a cutaway |

```js
import { applyTheme, readThemeParam } from '@core/themes.js';

let theme = applyTheme(readThemeParam(location.search, 'ink-toon', offered), { root: document.documentElement });
const stage = new Stage(element, { look: theme.three.look });
applyTheme(theme, { stage });          // lights, tone mapping, environment, outline colour, floor
// switch live: applyTheme(id, { root, stage }), then rebuild every content (materials are picked at build time)
```

`applyTheme(themeOrId, { root, stage, renderer, scene })` sets the CSS variables plus `data-theme`, `data-labels`,
`data-floor` (and `--page-art` for the map), calls `setLook`, recolours the ink edges, and with a stage calls
`stage.configureLook` and `stage.setFloor(createFloor(theme.floor))`; an unknown id gives `DEFAULT_THEME`.
Floors re-fit to every content (`userData.fit(sphere, groundY, azimuth)`); props stand left and right of the view.
Tests: `test/themes.test.js`.

**Contrast (contrast.js).** `contrastRatio(fg, bg, backdrop)` (WCAG; translucent colours laid over the backdrop),
`contrastFailures(tokens, { min: 4.5, extra })` checks ink / muted on card and paper, on-accent on accent, accent-text
on card, on-chip on chip, plus shell pairs `[name, fg, bg, backdrop?]`. Every shell test runs it for its themes; a
theme switch never needs a rebuild of the render modes: `RenderModes.setColors({ paper, ink, accent, shadedInk })`.
Tests: `test/contrast.test.js`.

## Added by iso shell

Two small modules without three.js, for SVG/DOM shells. Tested in `test/routeTween.test.js`.

| Module | Exports | Pure? |
|---|---|---|
| `routeHash.js` | `parseRoute(hash) → segments`, `formatRoute(segments) → '#/a/b'`, `writeRoute(segments, { replace })` | parse/format |
| `tween.js` | `tween(seconds, onFrame(easedT, rawT), { ease, reduced }) → cancel`, `easeInOutCubic`, `lerp`, `unit`, `prefersReducedMotion` | easing |

- `routeHash.js`: path-style hash for course → lesson → step views (`#/qos/3`); segments are URI-encoded.
  `writeRoute` uses replaceState like `writeUrlState`, so it never fires `hashchange`.
- `tween.js`: requestAnimationFrame tween that ends with `onFrame(1, 1)`; reduced motion, zero seconds or no
  requestAnimationFrame → one call with 1. `motion.js` has easing too but imports three.js.

## Added by story shell

Three modules for scroll-driven stories (any shell can use them). Pure parts are tested in
`test/storyHelpers.test.js`.

| Module | Exports | Pure? |
|---|---|---|
| `keyframes.js` | `sampleTrack(keys, progress, { hold, ease })`, `holdEase`, `smootherstep`, `mixValue`, `segmentAt`, `stopProgress`, `nearestStop`, `lerp` | yes |
| `scrollStory.js` | `ScrollStory`, `scrollProgress`, `stopScrollTop`, `approach`, `stepIndex`, `prefersReducedMotion` | helpers |
| `leaderLabels.js` | `LeaderLabels`, `layoutLeaders` | `layoutLeaders` |

- `keyframes.js`: one key per stop (numbers, arrays, objects of those; other values switch half way). Between two
  stops the value eases with a hold at both ends, so the picture rests near each stop. Monotonic and continuous.
- `new ScrollStory({ count, scroller, halfLife, reducedMotion })`: the page scrolls natively; `update(seconds)` →
  smoothed progress 0..1 (instant with reduced motion), `index` (nearest stop), `onStop(cb)`, `goTo(i, { instant })`,
  `next()`, `back()`. Stops sit at `i / (count - 1)` of the scroll range: give the page one 100vh spacer per stop.
- `new LeaderLabels(layer, stage, { offset, rowHeight, bounds(), center() })`: `set([{ id, text, point() }])`, then
  `update()` every frame. Tags sit in two aligned columns left / right of `center`, never overlap, stay in `bounds`;
  a thin polyline joins each to its 3D point. Style `.leader-tag` and `.leader-lines` in the shell.
