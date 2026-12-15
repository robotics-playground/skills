# RoverKit — build & simulate a robot car

- URL: https://roverkit.vercel.app/ (hash routes `#parts` … `#drive`)
- Author: Dilum Sanjaya (header links to x.com/DilumSanjaya). Same author as `../dilum-lab` and the warehouse app.
- Taken: 2026-12-15. Screenshots: `screenshots/NN-<step>-1440.jpg` (all 10 steps). Bundle: `_raw/` (not in git).
- **Closest reference to our build-guide mode.** Same idea as our template (lessons + 3D + sim), much higher model detail.

## 1. Archetype

Step-by-step **build guide + simulator**. 10 steps in 3 phases: GET READY (1), BUILD (2–8), PROGRAM (9), SIMULATE (10).

## 2. Layout

```
┌ header: logo │ "Designed by" X chip ············ BOARD [Arduino UNO|ESP32]  [🌐 EN ▾]  [⚙] ┐
├──────────── 3D stage card (≈ 65 % width) ───────────┬──── step panel (≈ 32 %) ──────────┤
│ title chip "WORKBENCH · Step 8 · Wire it up"        │ big step number badge "08"          │
│ (drive: TEST ARENA + KPI tiles + minimap + flow)    │ kicker "BUILD · STEP 8 OF 10"        │
│                         right rail: ⏸ 1× + − ⧉      │ H1, paragraph, lists, NOTE box       │
├──────────── step strip: 10 thumbnail cards with number + name, ‹ › ────┤ ← Back   ←→   Next: … → │
```

- Cards on a warm cream page, large radius, soft shadow. Step strip thumbnails are pre-rendered images of the car at that step (`steps.webp` sprite).
- Panel content per step type: BOM checklist with count (0/11) and tools (step 1); "YOU'LL NEED" + "DO THIS" checklist with count (0/3) + NOTE (build steps); PIN MAP table with pin chips (wiring); sketches with tabs, Copy/Download, and an "IF SOMETHING'S WRONG" troubleshooting list (code); drive controls + serial monitor (drive).

## 3. Style tokens (visual)

- Background warm cream (#f7f1e3-ish), white cards, navy text, **amber/yellow accent** for current step, primary buttons, toggles; navy chips for pins.
- Fonts: Oswald (condensed headings, all caps), Roboto Condensed (body), JetBrains Mono (code, serial). Bundled woff2, no CDN.
- Icons: simple line icons in round badges.

## 4. 3D look (from the bundle)

- **Vanilla three.js r187** (no React), one `three` chunk + 300 KB app code. All models procedural.
- `WebGLRenderer({antialias, alpha})`, `toneMapping = 7` (NeutralToneMapping), shadows on (PCF), **`RoomEnvironment` via PMREM** as scene environment (intensity 0.75) — gives soft studio reflections without HDR files. Hemisphere light + key light. Fog far away to fade the floor.
- `MeshPhysicalMaterial` everywhere: tyres with `sheen` + a generated roughness map for tread; rims with `clearcoat`; acrylic decks `transparent, opacity .16, clearcoat 1, envMapIntensity 1.8, depthWrite false` plus a tinted edge material; brass standoffs metallic.
- `ExtrudeGeometry` with small bevels (0.03) for every plate; tyres from a shape with 64 curve segments and bevel; `TubeGeometry` for wires; `InstancedMesh` for repeated small parts.
- Adaptive pixel ratio: if frames take > 45 ms repeatedly, pixel ratio drops (×0.75, min 0.5).
- Cutting mat floor (green, grid lines, ruler numbers) during build; cream tiled arena with cardboard boxes during drive.
- Overlay renderer (CSS2D style) for labels on parts.

## 5. 3D detail inventory (why it looks real)

- Acrylic decks: transparent with visible edges, real cut-outs, slots and mounting holes; brass hex standoffs; M3 screw heads.
- TT motors: yellow gearbox with seam line, motor can, leads soldered to tabs, T-brackets.
- Wheels: deep tread pattern, yellow rims with spokes and hub.
- Arduino UNO + Sensor Shield: header rows (G/V/S), USB-B and barrel jack, chips, silkscreen.
- L9110S driver (red PCB, blue screw terminals), HC-SR04 (two silver transducers, blue PCB), SG90 servo + horn, 18650 holder with two blue cells, red 10 mm LED, buzzer, slide switch, green screw-terminal DC plug.
- Jumper wires: F–F with black housings, colour per signal, arching over parts; hook-up wire red/black twisted.
- Parts-layout mat (step 1): every BOM part laid out flat with a label chip, like a kit unboxing photo.
- Part count per hero object: car ≈ 40+ distinct parts, each with 3–20 meshes.

## 6. Behaviour and functions (tested in Chrome)

- **Assembly animation per step**: parts of the current step fly in/settle; ⏸/▶ pause and `1×` playback speed on the right rail. Earlier steps stay built.
- **Hover a checklist / pin-map row** → the rest of the car turns into a translucent ghost and only that wire/part stays solid and coloured (`screenshots` of wiring hover were inspected). Rows also auto-cycle the highlight while the animation plays.
- **Exploded view** button (`E`): lifts the battery deck, controller deck and standoffs apart on vertical axes.
- **Click a part in 3D** → the right panel swaps to a **part card**: category, name, one paragraph, SPECS table (voltage, capacity, holder, note), "← Back to step 8 · Wiring", footer "Fitted in step 7 · Power → Go to step 7". Esc closes.
- **Board switch** UNO ↔ ESP32 in the header: changes the controller model, pin map, and the code.
- Step 1 (parts mat): hover a BOM row → finds the part on the mat; click a part → details. Checklists count ticks and save progress in `localStorage` (`roverkit:progress`).
- Code step: two sketch tabs (wiring test, obstacle avoider), Copy and Download buttons, troubleshooting list (symptom → fix). Program flow chart drawn in the 3D card.
- **Drive step (simulator)**:
  - WASD / arrow pad, Space stop, `1–3` mode (Manual / Auto / Stop), `L` LED, `B` buzzer, `C` chase camera. Speed slider, servo slider, LED and buzzer toggles.
  - KPI tiles over the 3D: DISTANCE (cm, turns red when close), SPEED %, MODE, SERVO °.
  - Ultrasonic **beam** drawn as a red cone with a hit dot on the obstacle.
  - **Auto mode** runs the same logic as the Arduino sketch: drive, stop at 22 cm, LED + beep, look right/left, turn to the side with more room, back up when stuck.
  - **Serial monitor** panel prints the same lines the real sketch prints (distance, "Obstacle at 21.5 cm – scanning", "Left 151 cm, right 107 cm", "Turning LEFT").
  - **Live program flow chart** (mini, expandable to a modal): the active decision box lights up; clicking a box shows its source lines (`roverkit_uno.ino · lines 84-89`) and a plain-English explanation ("Is the way clear?").
  - **Minimap** (top-down 3 × 3 m arena) with car and obstacles; **arena editor** modal: drag obstacles, square handles resize, round handle rotates; Shift = 5 cm / 15° steps, Alt = size from middle, Undo/Reset/Cancel/Save; simulation pauses while editing.
  - Settings modal: Drive step connects to **Simulator** or **Real car (ESP32 Wi-Fi)**; toggles: buzzer through speakers, show ultrasonic beam, camera follows the car; Reset simulation.
- Keyboard: ←/→ change steps. Language menu (EN + others).

## 7. Text style

- Plain, exact, beginner-safe instructions; every number with a unit; reasons given ("Red on the inner tab … is what lets you join red to red in step 4").
- NOTE boxes for safety and "why" explanations (protected 18650 cells, PWM pins vs Servo library timer).
- Troubleshooting list: symptom as heading, fix as one or two sentences.

## 8. Copy (pattern only) / do not copy

- Copy: phase kicker + big step number; hover-to-isolate (ghost the rest); click-part → spec card with "fitted in step N"; exploded view; parts-mat step; checklist counters with saved progress; board/variant switch that changes model + pins + code; sim that runs the **same logic as the firmware** with matching serial output; live flow chart linked to code lines; arena editor; adaptive pixel ratio; RoomEnvironment + physical materials.
- Do not copy: RoverKit name, logo, exact colours combo, text, or the car model code.
