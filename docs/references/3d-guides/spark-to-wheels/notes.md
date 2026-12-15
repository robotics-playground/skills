# Spark to Wheels — how a car works

- URL: https://spark-to-wheels.vercel.app/ (hash route per lesson, e.g. `#four-stroke`, `#disc-brakes`; the app reads the hash on load only, so add `?r=1` to force a reload when scripting)
- Author: Dilum Sanjaya. PromptShipped: https://www.promptshipped.com/app/spark-to-wheels-how-a-car-works-built-with-claude. Made with Fable 5.2 + Opus 5.5. three.js r186.
- Taken 2026-12-15. Screenshots: `screenshots/<lesson>-1440.jpg` (7 lessons). Bundle and chunks in `_raw/`.

## 1. Archetype

**Explainer course (lesson guide)**: 32 lessons in 8 chapters (engine, air and fuel, ignition, transmission, driveline, steering, brakes, suspension). Each lesson = one labelled, animated **cutaway** machine. 21 languages.

Lesson ids: abs, automatic-gearbox, carburettor, clutch, cooling, diesel, differential, disc-brakes, distributor, driveshafts, drum-brakes, dual-clutch, electronic-ignition, four-cylinders, four-stroke, four-wheel-drive, front-suspension, fuel-injection, limited-slip, lubrication, macpherson-strut, manual-gearbox, power-steering, rear-axle, recirculating-ball, rotary, spark-advance, steering, torque-converter, turbocharger, two-stroke, valve-timing.

## 2. Layout

```
┌ logo "SPARK TO WHEELS" ·········· [X designed by] [🌐 EN ▾] [⚙] ┐
├── 3D stage card (≈ 63 %) ──────────────────┬── lesson panel (≈ 33 %) ─────────────┤
│ hint chip "Drag to turn · Scroll to zoom"  │ tabs: OVERVIEW · KEY PARTS · STEPS ·  │
│ leader-line labels on every part           │       CONTROLS                         │
│ faint watermark                            │ prose + an inline SVG diagram card    │
│                     + − ⟳ ⌂ (bottom-right) │ ("THE FOUR STROKES", expandable ⤢)    │
├── chapter pill "THE ENGINE ▴" + lesson cards (number, thumbnail, title, "10 parts", ✓, ⏸) ──┤ footer: chapter › LESSON 1 OF 8  ← → │
```

- Chapter pill opens a CHAPTERS menu: 8 chapters with "8 lessons · 8 ready".
- Lesson cards: number badge, rendered thumbnail of that lesson's machine, title, part count, ✓ when done, ⏸ on the playing one.

## 3. Style tokens

- Warm cream page with faint grid, white cards, dark red (#b8322a-ish) accent: active tab, chapter pill, next button, active card border. Thin red rule under the header.
- Labels: small uppercase condensed text in white boxes with thin dark border; leader lines thin black.
- Fonts: condensed bold headings (Oswald-like), clean sans body, uppercase tracked tab labels.

## 4. 3D look (from chunks `kit.js`, `stage.js`)

- **Toon shading with gradient maps** (`MeshToonMaterial`, `gradientMap`) mixed with `MeshStandardMaterial`/`MeshPhysicalMaterial` for metals; ink outlines.
- **Cutaways with clipping planes** (`clippingPlanes` used ~30 times): engine block, gearbox case, brake servo are cut open; cut faces show a darker cap colour.
- **Particles** (`Points`) for air (blue dots), fuel mist, burning gas and exhaust flow through pipes; coloured fluid volumes (blue air/fuel, orange burning, red burned gas; yellow oil in the sump).
- `InstancedMesh` for gear teeth/repeated parts, `ShaderMaterial` for flows/glows, `LatheGeometry`/`ExtrudeGeometry`/`TubeGeometry` for pistons, gears, pipes.
- Orthographic-like flat isometric framing, soft drop shadow on the floor, warm light.
- Separate thumbnail renderer (`thumbs.js`) for the lesson cards.

## 5. 3D detail inventory

- Four-stroke: cut cylinder head with two camshafts, buckets, springs, valves; spark plug; fuel injector; piston with rings and pin; con-rod; crankshaft with counterweights; sump with oil; finned air filter; curved intake (blue) and exhaust (red, glowing) pipes; muffler with baffles.
- Manual gearbox: cut case with ribs and bolts, input shaft with splines, mainshaft, layshaft, helical gears with real tooth counts, synchro sleeves, baulk rings, selector forks and rods, gear lever with ball joint, reverse idler. Copper vs steel materials.
- Disc brakes: pedal with pivot, brake servo (vacuum booster) cut open with diaphragm and spring, master cylinder with pistons, reservoir, brake pipe, caliper with piston and pads, vented disc.
- Every lesson: 8–12 named parts, each labelled.

## 6. Behaviour and functions (tested)

- Machine animates continuously (four-stroke cycle running). Drag to turn, scroll to zoom; zoom +/−, reset rotation, home buttons.
- **OVERVIEW** tab: 2–5 paragraphs + an inline 2D diagram (SVG) of the cycle states, expandable.
- **KEY PARTS** tab: list with a small render of each part + one-line role. **Hover a part row → its label turns red and the part highlights in 3D.**
- **STEPS** tab: numbered phases ("Intake: in", "Compression: squeeze", "Power: bang", "Exhaust: out"); the current phase is highlighted live as the animation runs.
- **CONTROLS** tab: SPEED slider (%), "STOP EACH STROKE" on/off, and a **live state table** (crankshaft angle 208° · turn 1 of 2; camshafts 104°; piston going up; intake valve shut; exhaust valve shut) plus "2 of 4 · Compression".
- Lesson cards show progress ✓; footer arrows go to previous/next lesson. Chapter menu shows readiness.
- Language menu (21 languages; lesson texts lazy-loaded per language).

## 7. Text style

- Physics explained with numbers and everyday comparisons kept literal ("a push of the driver's foot … 15 kg at the pad is 58 kg at the pad"). One machine per lesson, explained in the order the energy flows.

## 8. Copy (pattern) / do not copy

- Copy: cutaway via clipping planes with capped cut faces; particles for fluids; label leaders on every part; tabs Overview / Key parts / Steps / Controls; live state table synced to the animation; stop-at-each-phase toggle; hover part list ↔ 3D highlight; thumbnails rendered from the same scenes.
- Do not copy: name, logo, red/cream combo as-is, texts.
