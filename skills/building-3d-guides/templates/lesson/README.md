# 3D hardware guide template

Interactive 3D build guide: Vite + three.js, toon look, lessons with callouts, a routed perfboard with
X-ray and flip views, a real machine model, and a "Try it yourself" simulation panel.

The example build is a two-channel LED dimmer: an MCU module drives two LED strips through NPN transistors.
Replace it with your build.

## Quick start

```bash
npm install
npm test        # board, docs and simulation checks
npm run dev     # http://localhost:5173
npm run build   # static site in dist/
```

Optional:

```bash
npm run machine-model -- path/to/machine.step   # CAD model of the machine, see machineScene.js
npm run export-artifact                         # prepare dist/ for a Claude artifact
```

## Adapt to your build, in this order

| Step | Files |
|---|---|
| 1. Build docs: BOM, pin map, wiring doc with placement table, net table and firmware block | `docs/` |
| 2. Guide name, tagline, storage key, currency, open items | `src/data/guide.js` |
| 3. Board layout table; run `npm test` until the board tests pass | `src/board/layout.js`, `test/board.test.js` |
| 4. 3D model per part type; silkscreen labels | `src/three/parts/*.js`, `src/three/boardModel.js` |
| 5. Simulation and generated config | `src/sim/*.js`, `test/sim.test.js`, `test/firmwareConfig.test.js` |
| 6. One scene per lesson | `src/three/scenes.js`, `src/three/machineScene.js` |
| 7. Lesson texts and callouts | `src/data/lessons.js`, `src/ui/schematics.js` |
| 8. Colours and fonts (optional) | `src/style.css`, `src/main.js` font imports |

After step 3, break each board test once (swap two pins, move one part) and check that it fails.

## Licences

three.js: MIT. Fonts (Barlow, Barlow Semi Condensed, JetBrains Mono) through `@fontsource`: SIL Open Font License.
Check the licence of any CAD model before you publish a guide that contains it.
