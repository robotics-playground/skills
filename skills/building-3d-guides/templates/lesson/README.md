# Lesson shell: build guide / explainer course

Interactive 3D guide: Vite + three.js, toon or physical look, lessons with callouts, step playback that builds the
scene, hover-to-isolate, part cards, exploded view, X-ray and flip, a "Try it" simulation panel, shareable URLs.
Shared modules come from core (`@core/...`, see `../core/README.md` or `src/core/` in a scaffolded project).

The example build is a two-channel LED dimmer: an MCU module drives two LED strips through NPN transistors on a
perfboard with three M2 standoffs. Replace it with your build.

## Quick start

```bash
npm install
npm test        # docs, board, lesson data and simulation checks
npm run dev     # http://localhost:5173  (?theme=workbench another style, ?look=physical only the material look, ?low=1 low quality)
npm run build   # static site in dist/
```

Optional:

```bash
npm run machine-model -- path/to/machine.step   # CAD model of the machine, see machineScene.js
npm run export-artifact                         # prepare dist/ for a Claude artifact
```

## What the user can do

| Action | How |
|---|---|
| Play the steps of a lesson | playback bar over the scene: restart, back, play/pause, speed 0.5×/1×/2×, forward; `Space`, `←`, `→`, `Home` |
| See one part alone | hover a row in Parts (parts, pin map, BOM) or Steps: the rest turns into a ghost |
| Part card | click a part in 3D: name, role, specs with sources, "fitted in lesson N, step M → Go"; `Esc` closes |
| Exploded view | toolbar button or `E` |
| Camera | drag / WASD pan, right-drag orbit (also under the board), `Q` / `R` rotate, scroll zoom, Flip, X-ray |
| Share a view | the address keeps lesson, step and explode: `#board&step=3&explode=1` (and the style: `?theme=workbench`) |
| Compare styles | STYLE picker in the left navigation: the scene rebuilds in the new theme, same lesson and step |
| Progress | steps tick when playback passes them; a lesson with all steps ticked is done (saved in this browser) |

## Adapt to your build, in this order

| Step | Files |
|---|---|
| 1. Build docs: BOM, pin map, wiring doc with placement table, net table and firmware block | `docs/` |
| 2. Guide name, tagline, storage key, currency, open items, `theme` + `themes` (picker), `camera` | `src/data/guide.js` |
| 3. Board layout table (incl. mounting holes); run `npm test` until the board tests pass | `src/board/layout.js`, `test/board.test.js` |
| 4. 3D model per part type (`part(label, pins, { ref })` with the BOM ref); silkscreen labels; explode distances | `src/three/parts/*.js`, `src/three/boardModel.js` |
| 5. Simulation and generated config | `src/sim/*.js`, `test/sim.test.js`, `test/firmwareConfig.test.js` |
| 6. One scene per lesson; register groups (`builder.group(key, ...)`) and explode vectors | `src/three/scenes.js`, `src/three/machineScene.js` |
| 7. Lesson texts, callouts and steps (`{ text, parts: [keys] }`) | `src/data/lessons.js`, `src/ui/schematics.js` |
| 8. Part card facts (role, specs with sources) | `src/data/parts.js` |
| 9. Colours and fonts (optional): copy a theme of `THEMES` (`src/core/themes.js`) under a new id, change its tokens, list it in `GUIDE.themes` | `src/core/themes.js`, `src/main.js` font imports |

After step 3, break each board test once (swap two pins, move one part) and check that it fails.
`test/lessons.test.js` checks that every step key is a BOM ref or a known scene group and every listed part has a card.

## Themes and style boards

`GUIDE.theme` picks the style; `GUIDE.themes` lists the ones the STYLE picker offers (`[]` hides it). The shell offers
four core themes (`src/core/themes.js`, API in the core README):

| Theme | Page | 3D | Floor | Labels |
|---|---|---|---|---|
| `ink-toon` (default) | paper grid, navy ink, orange | toon + ink outlines | page grid shows through | chip cards |
| `workbench` | cream, white cards radius 16, amber current step | physical materials, RoomEnvironment, Neutral | green cutting mat, grid, cm ruler, 45° guides | chip cards |
| `cutaway-textbook` | cream grid, red accent and header rule | toon + physical metal | cream mm grid | boxed caps, solid ink leaders |
| `themed-map` | parchment with contours, forest-green rail and tags, orange step | toon | contour map, pines and rocks at the edges | dark-green tags |

All shell CSS reads the theme variables (`src/style.css` has no colour of its own outside the `:root` defaults).
A lesson with `section: { keys, normal }` opens with a section cut (core `cutaway.js`) in themes with
`scene.sections` (the board lesson cuts through J3 and the MCU module in `cutaway-textbook`).

Style boards (`references/idea-preview.md`, gate 1): one 1440 x 900 screenshot per offered theme of the same view.

```bash
npm run dev                                   # or: npm run build && npm run preview
npm run style-boards -- --url http://localhost:5173/   # docs/preview/style-<theme>.jpg
# options: --lesson board --step 99 --themes workbench,themed-map --out docs/preview --wait 3500
```

The tool drives `playwright-cli` (installed globally), waits for the loader and the last step, and prints the console
error count per theme.

## Model detail

Every hero part follows `references/detail-standard.md`: real dimensions with a `// (datasheet|listing|estimate)` comment,
bevelled bodies (`roundedBox`, extrude bevel), fasteners (`@core/hardware.js`), real resistor colour bands
(`resistorBands(ohms)`), header pins, silkscreen text, three or more material kinds (`material(color, { kind })`).

## Files

| Path | Job |
|---|---|
| `src/main.js` | Wiring: stage, selection, playback + assembly, explode, URL state, panel, keys |
| `src/three/lessonBuilder.js` | Core SceneBuilder + boards (groups per BOM ref, wires, mounts, explode, X-ray) |
| `src/ui/panel.js` | Tabs Overview · Parts · Steps · Try it, and the part card |
| `src/ui/tryPanel.js` | Config, run button, sliders, toggles, graph, console (reads the simulation interface) |
| `src/data/parts.js` | Part card data, `lessonSteps`, `fittedIn` |

## Licences

three.js: MIT. Fonts (Barlow, Barlow Semi Condensed, Oswald, JetBrains Mono) through `@fontsource`: SIL Open Font License.
Check the licence of any CAD model before you publish a guide that contains it.
