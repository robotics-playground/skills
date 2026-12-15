# Story shell: scroll-driven 3D story / tour

One hero object told in scroll stops (pattern of the solarise "Biggest in the Universe" scroll tour, the
techartist guided rooms and the sael.net lens cutaway). The page scrolls natively: wheel, trackpad, touch,
scrollbar, keys and the dot rail all move one story progress value 0..1. Camera path, explode channels, cutaway
depth, focus (the rest ghosted) and labels are **pure functions of that progress** (`src/story/timeline.js`),
so the whole story is tested without WebGL. Shared modules come from core (`@core/...`, see
`../core/README.md` or `src/core/` in a scaffolded project).

The example is **"Inside a hobby servo"**: a standard-size servo (SV-3003, an original example design whose
outside numbers follow the public Futaba S3003 datasheet) in 8 stops: the servo → the case opens → DC motor →
gear train (4 stages, 300 : 1) → output shaft + feedback pot → control board → the control loop (live) → back
together + spec sheet. Replace it with your object.

## Quick start

```bash
npm install
npm test        # timeline, hash, gear train, control loop, part list / model
npm run dev     # http://localhost:5173   (?low=1 low quality)
npm run build   # static site in dist/
npm run export-artifact   # build + list the files for publishing as a Claude artifact
```

## What the reader can do

| Action | How |
|---|---|
| Move through the story | scroll (wheel, trackpad, touch), `↓` `PageDown` `Space` next, `↑` `PageUp` back, `Home` / `End`, `1`–`8`, or click a stop on the rail |
| Share a stop | the address keeps it: `#gears` (or `#4`); opening the link jumps there |
| Read | one fact card per stop: title, 2–3 sentences, one number with unit and source; name tags with leader lines on the stop's parts; hover any part for its name |
| Play (stop 7) | slider 1000–2000 µs → target angle; P control drives the motor; the horn turns no faster than the gear ratio allows; readouts and a live error chart |
| Keys | `?` shows the key map, `Esc` closes it, `M` sound on / off (off by default; a soft tick per stop, no audio files) |
| Reduced motion | `prefers-reduced-motion: reduce` → instant cuts: the picture snaps to the nearest stop, cards do not slide, the gears do not swing on their own |

## Style

Recipe **"Dark lab"** (`references/style-recipes.md`): near-black page, glass cards, one cyan glow, physical
materials under RoomEnvironment, a cool rim light, slow eased camera. `main.js` applies the core theme
`dark-lab` (`@core/themes.js`: CSS tokens, physical look, tone mapping, lights) with the fonts swapped for the
bundled Barlow / Barlow Semi Condensed / JetBrains Mono, and keeps its own studio floor (grid that fades out,
`src/three/storyScene.js`). Tokens the theme does not set (`--bg-2`, `--grid`, `--ease`) are in `src/style.css`.

## Adapt to your object, in this order

| Step | Files |
|---|---|
| 1. Product data: specs with a source (`datasheet` / `listing` / `convention` / `estimate` / `decided` / `derived`), named parts (≥ 30 for a hero), layout | `src/data/servo.js` |
| 2. Logic outside rendering: here gear maths and the control loop; keep them pure and tested | `src/sim/*.js`, `test/gears.test.js`, `test/servo.test.js` |
| 3. Story text: one entry per stop (title, body, fact with unit + source, label refs, `interactive` / `spec`) | `src/data/story.js` |
| 4. Timeline keys: one per stop: camera (target, azimuth, polar, distance), explode channels, cut, focus refs, demo | `src/story/timeline.js` |
| 5. Model: one named group per part (`named(ref)`), explode vectors per channel (`explode('lid', obj, [0, 24, 0])`), cut targets, spinning groups | `src/three/servoModel.js`, `shapes.js` |
| 6. Per-frame application: channels → `setOffset`, spins from the sim, cable rebuild | `src/three/storyScene.js` |
| 7. Cards, rail, help, the interactive card | `src/ui/cards.js`, `src/ui/controlPanel.js` |

After step 2, break one test on purpose (e.g. change a tooth count, or set `kp` to 0) and check that it fails.

## How the timeline works

- `KEYS[i]` holds the picture at stop `i`. `stateAt(progress)` finds the segment between two stops and eases with
  a hold (`holdEase`, 18 % at each end), so the picture rests while the reader reads and moves only between stops.
  Camera, `lid`, `gears`, `base` and `cut` are continuous; `focus`, `labels`, `demo` and the card follow the
  nearest stop.
- Tests check: no camera jump between adjacent progress values (4000 samples), stop index and blend never go
  backwards, every stop is reached with exactly its key, reduced motion snaps, hash round-trip.
- `frameDistance` moves the camera back on tall screens; `camera.setViewOffset` shifts the picture away from the
  card (right on desktop, up on phones).

## Rules this shell keeps

- The camera belongs to the timeline: OrbitControls are off and touch on the canvas scrolls the page.
- Motion comes from logic: gear and motor angles are `gearAngles(outputAngle)`; the output angle is the servo
  simulation (`ServoSim`), which also runs the demo swing at the inside stops.
- Material swappers run in a fixed order whenever focus or cut changes: `selection.restore()` → `cutaway.enable()`
  → `selection.isolate(focus)`.
- Every fact in 3D is also text: all cards are in the page (inactive ones `inert`), the spec sheet is a table.
- `window.__story` exposes `{ stage, story, sim, content, cutaway, selection, quality, stateAt, goTo }` for
  browser checks (playwright).

## Files

| Path | Job |
|---|---|
| `src/main.js` | Wiring: theme, stage, scene, cutaway, selection, leader labels, scroll story, keys, hash, frame loop |
| `src/data/servo.js` | Specs with sources, gear train, layout, 40 named parts, spec sheet rows |
| `src/data/story.js` | The 8 stops: text, facts, label refs; `RATIO_MATHS` |
| `src/story/timeline.js` | Keys per stop, `stateAt`, camera position maths, hash helpers |
| `src/sim/gears.js` | Stages, total ratio, gear angles, axis layout (centre distances from tooth counts) |
| `src/sim/servo.js` | Pulse → angle, P control with dead band, motor lag, speed limit, 20 ms pulse latch, `ServoSim` |
| `src/three/servoModel.js` | The servo in code: case, tabs, grommets, eyelets, screws, motor, gears, pot, board, cable, connector |
| `src/three/shapes.js` | Gear outlines with real teeth, rounded rectangles, arc sectors, vertical extrusion |
| `src/three/storyScene.js` | Floor, rim light, `apply(state, outputAngle)` |
| `src/ui/*.js` | Cards + rail + spacers + key map, stop-7 control panel and chart, optional sound |
| `tools/export-artifact.mjs` | Prepares `dist/` for a Claude artifact |

## Licences

three.js: MIT. Barlow, Barlow Semi Condensed and JetBrains Mono through `@fontsource`: SIL Open Font License.
The SV-3003 is an original example; outside dimensions, mass, torque and speed are from the public Futaba S3003
datasheet; inside numbers are estimates or design choices and are marked so.
