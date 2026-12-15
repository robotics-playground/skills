# Templates: one core, three shells

```
templates/
  core/      shared modules (stage, materials, selection, explode, playback, URL state, progress, quality, ...)
  lesson/    build guide / explainer course: lessons, step playback, panel tabs, part cards, try-it panel
  world/     ops dashboard over a 3D world (built on core)
  tour/      product tour / simulator on an engineering drawing sheet (built on core)
  story/     scroll-driven 3D story: one hero object, stops with fact cards (built on core)
  iso/       step-by-step concept lessons drawn as isometric SVG, no WebGL (uses non-3D core only)
  scaffold.mjs
```

Each shell is a complete Vite + three.js app (vanilla JS). It imports shared code as `@core/...`; its
`vite.config.js` points that alias to `./src/core` when the folder exists (a scaffolded project) and to
`../core/src` otherwise (inside this repository). `three` is deduplicated, so core never loads a second copy.

## Pick a shell

| Shell | Mode (references/modes.md) | Layout | Typical input |
|---|---|---|---|
| `lesson` | Build guide, explainer course | stage + tabbed panel (Overview · Parts · Steps · Try it) + lesson strip | BOM, pin map, wiring doc; or one machine per lesson |
| `world` | Ops dashboard, playground | full-bleed world + KPI cards + inspector + table, one sim loop | entities, states, events |
| `tour` | Product tour, simulator | drawing sheet + hero object + system toggles, render modes, ortho views, telemetry | product specs, parts, CAD |
| `story` | Product tour (one linear visit), pitch, "inside X", scale story | full-bleed scene + scroll stops + fact cards + progress rail | one hero object, 6–10 stops of text and numbers |
| `iso` | Explainer course for abstract topics (software, protocols, data) | course tree + iso SVG diagram + stepper + code card + live state | concepts, step states, code snippets |

Which shell and which theme to use: `../references/choose-layout-and-style.md`. Themes: `core/src/themes.js`, preview any 3D shell with `?theme=<id>` and `npm run style-boards`.

## Start a project

```bash
node templates/scaffold.mjs lesson ../my-guide     # or world / tour / story / iso
cd ../my-guide
npm install
npm test
npm run dev
```

The scaffold copies the shell (without `node_modules` and `dist`) and copies `core/src` to `src/core`. The new
project has no link back to this repository; update core there by copying `core/src` again.

## Work inside this repository

```bash
cd templates/core   && npm install && npm test                    # core unit tests
cd templates/lesson && npm install && npm test && npm run build   # shell tests and build
```

A change to core must keep every shell green. Core API: `core/README.md`. Shell details: each shell's `README.md`.
