---
name: building-3d-hardware-guides
description: Use when a user wants an interactive 3D web guide, preview, or lesson site for a hardware or electronics build (perfboard or PCB, wiring harness, enclosure, parts mounted on a machine or furniture), in the style of learn-esp32 or learn-arduino sites, so they can see how it works and how to assemble it. Also use when adding a real machine or room model (STEP, CAD) to such a guide, or publishing it as a Claude artifact share link.
---

# Building 3D Hardware Guides

## Overview

The user builds from the guide, so the guide must show the build **as it will really be**: parts in real holes, wires ending on the correct pads, the box on the real machine. The build documents (BOM, pin map, wiring doc) are the source of truth. The guide imports them, and tests prove the 3D board matches them.

`template/` is a working starter app (Vite + three.js, toon style) with a small example build: a two-channel LED dimmer. Copy it, then replace the example. Its `README.md` lists what to change, file by file.

## Template rule: 70 % template, 30 % adapt

- **Keep about 70 % from the template.** App shell, stage, toon style, UI modules, lesson object shape, docs-import pattern, test pattern, tools. Do not rewrite a module that works only to change its style.
- **Adapt about 30 % to the real use case.** Change what the build really needs. A mechanical build has no perfboard: replace the board layout and board tests with an assembly table (parts, screws, joints) and tests against it. Add scene features the build needs (exploded view, part-by-part reveal).
- Before you start, list which template modules you keep, change, or drop, and why. Show the list to the user.
- A template feature that does not fit the build is dropped, not faked. Example: no X-ray or Flip button when there is no board.

## Workflow

1. **Collect the build docs.** BOM (CSV), pin map (CSV), wiring doc with a placement table and a net table. If they do not exist, write them with the user first. The guide never holds the only copy of a fact.
2. **Ask first** (see below). Use multiple-choice questions with previews.
3. **Copy `template/`**, run `npm install`, `npm test`, `npm run dev`. Confirm that the example works before you change it.
4. **Data and board**: change `src/data/guide.js`, the docs, `src/board/layout.js`. Make the tests pass. Then break each test once on purpose and watch it fail. See `references/board-layout.md` and `references/verification.md`.
5. **Parts and scenes**: one parameter block per part model, every value tagged datasheet / listing / estimate. One scene per lesson. See `references/style-and-scenes.md`.
6. **Lessons**: beginner text with highlighted key words. See `references/lesson-writing.md`.
7. **Machine model** (optional): STEP to GLB, place parts from sub-meshes. See `references/machine-model.md`.
8. **Verify** in Chrome: every lesson, X-ray, Flip, phone width, console. See `references/verification.md`.
9. **Publish** (only when the user wants a link): `references/publish-artifact.md`.

Module map and data flow: `references/architecture.md`.

## Contract: the finished guide

1. **Data imported, not copied.** BOM, pin map and config come from the doc files at build time. Tests fail if a total, a pin or a config block differs from the docs.
2. **Board from a layout table**: hole coordinates, body outline and net per pin for every part. Tests: pin nets equal the docs net table; parts equal the docs placement table; no shared hole; no body overlap; every net routed and connected; no wire on another net's pad.
3. **Compact board**: plugs of one load side by side on one edge, channel width set by the connector housings, no empty rows.
4. **Wires on the solder side**, routed on the grid. Top view stays clean; **X-ray** and orbit-under / **Flip** show the wiring.
5. **Machine placement from sub-meshes** (screw heads, connector, shaft side), never from an assembly bounding box. Screenshot every placement for the user.
6. **Beginner text**: 2–3 sentence intro, **key words** highlighted, "Key words" box, short numbered steps, safety warnings word for word from the docs.
7. **Try-it panel**: real config snippet generated from the pin map, plus a simulation of the control loop with the faults the docs warn about.
8. **Honest numbers**: every value has a unit and a source; estimates are labelled in the UI; open items are listed on the Reference page.

## Ask first

- Scope: which lessons, which parts of the build, language.
- Box place and facing (electronics in or out, ports toward or away from the machine); length and width limits; what must stay uncovered.
- How the CAD model differs from the real machine (added kits, removed parts).
- Licence of any third-party CAD model before it goes into a public build.

On a conflict with geometry or docs: give the numbers and the options, do what the user picks, record the open item in the docs.

## Pitfalls

| Symptom | Fix |
|---|---|
| Wires through parts | Route on the solder side from the layout table |
| Tube invisible | Drop consecutive duplicate points before `TubeGeometry` |
| Crash on a 1-point wire | Skip routes with fewer than 2 points |
| Parts hidden behind a plug | Steeper camera (polar ≈ 40°); lead cables away from the parts |
| Part on the wrong face | Use sub-mesh boxes; check a screenshot |
| Board turned with two rotations goes the wrong way | Use one rotation about one axis, then check a screenshot |
| CSV row has extra columns | Quote fields that contain commas; the BOM total test catches it |
| Slow loader | Time it in a focused tab (background tabs throttle `requestAnimationFrame`) |
| Artifact publish refuses `.glb` | Ship base64 `.txt`; the template loader falls back to it |

## Done means

`npm test` and `npm run build` pass. Chrome screenshots of every lesson, the machine view, X-ray and Flip. Console without errors. 390 px width without horizontal scroll. The report separates verified items from estimates the user must measure.
