# Synthesis: what the references teach

Sources: see `README.md`. Each claim below points to a folder's `notes.md`.

## 1. Archetypes (modes for the skill)

| Mode | Input | Shell | References |
|---|---|---|---|
| **Build guide** | finished design + BOM/pins | stage + step panel + step strip; parts mat → assembly steps → wiring → code → simulator | roverkit, learn-arduino/esp32, electronics-101, our current template |
| **Explainer course** | a machine/process/concept | stage + tabbed lesson panel (Overview / Key parts / Steps / Controls) + lesson cards + chapter menu | spark-to-wheels, backcountry-101, algo-lab |
| **Product tour / showcase** | a finished product | one hero object, systems toggles, render modes, exploded view, spec table, live ortho views | er6-fable-rover, dilum-lab #05 #09 #14 #24 #37 #48, sael.net lens |
| **Ops dashboard / playground** | a system with many actors | full-bleed world + KPI cards + inspector + stepper + ops table; one sim loop | waretrack, dilum-lab #07 #27 #50 |
| **Simulator** | a mechanism or control logic | hero + live telemetry panels + controls, firmware-equivalent logic | er6 (kinematics), roverkit drive step, dilum-lab #22 #53 #59 |
| **Idea preview** | only an idea | concept image → style boards → greybox → detail (see § 6) | waretrack tutorial step 0, dilum "aesthetic first" rule |

A project can combine modes (RoverKit = build guide + simulator).

## 2. Style recipes (pick per product, never one house style)

| Recipe | Look | Fits | Seen in |
|---|---|---|---|
| **Workbench** | warm cream, white cards, amber accent, cutting-mat floor, physical materials (acrylic, rubber sheen, clearcoat) | build guides, kits | roverkit |
| **Ink toon** | paper + faint grid, toon gradient shading, ink outlines, one accent | hardware lessons | our template, learn-arduino |
| **Cutaway textbook** | cream page, red accent, clipped/capped cutaways, particle flows, leader labels | how-things-work | spark-to-wheels |
| **Drawing sheet** | beige paper, drawing frame + title block, mono uppercase, orange accent, shaded/line/x-ray modes, drafting dimensions | vehicles, machines, engineering products | er6 |
| **Soft toy world** | white/lavender ground, royal blue accent, flat colours + small bevels, soft shadows, round trees | ops dashboards, logistics, city/fleet | waretrack |
| **Themed map** | topographic/parchment ground matching the subject, stylised low-poly props | outdoor/how-to | backcountry-101 |
| **Iso SVG** | 2.5D isometric blocks, hatching for state, no WebGL | abstract concepts, data structures | algo-lab |
| **Dark lab / sci-fi** | dark background, glow, cinematic lighting | physics, premium products | sael.net, dilum-lab #36 #45 |
| **Ink drawing 3D** | pencil hatching on white, glowing flows | textbook science | techartist every-joule |

Each recipe needs: tokens (bg, card, ink, accent, status colours), fonts, renderer settings (tone mapping, shadows, environment), material set, floor treatment, label style.

## 3. 3D detail standard (the "detail level" the user wants)

What makes these models read as real, though all are code-generated (no Blender, no CAD):

1. **Real parts list**: model every BOM item as its own object with its real name (RoverKit ≈ 40 parts; spark lessons 8–12 named parts each).
2. **Real dimensions** from datasheets, then proportion check (Dilum: give the model servo sizes).
3. **Secondary detail on every hero part**: fasteners (screw heads, standoffs, nuts), seams and panel lines, edge bevels (0.03–0.09), connectors and headers, cable/wire runs with real colours, labels/silkscreen/decals, vents, treads, hinges, handles.
4. **Materials by physics**: `MeshPhysicalMaterial` with clearcoat (plastic rims), sheen (rubber), transmission/transparency (acrylic, glass), metalness for fasteners; or toon gradient for a drawn look. Environment light (`RoomEnvironment` via PMREM) for reflections without HDR files.
5. **Context props**: cutting mat, arena boxes, trees, roads, pallets, pot and mug — the scene around the hero sells scale.
6. **Motion from logic**: kinematics, IK, sim state — never keyframed fakes (Dilum: "positions are calculated mathematically").
7. **States**: assembled / exploded / x-ray / cutaway / line render; ghost-the-rest isolation on hover.
8. **Performance**: `InstancedMesh` for repeats (keep interactive items as normal meshes), adaptive pixel ratio, code-split per lesson/world, low-quality mode.

Minimum per hero object (proposal for the skill contract): ≥ 15 named sub-parts, fasteners modelled, bevelled edges, ≥ 3 material types, one label/decal, and an exploded or isolate view.

## 4. Behaviour patterns (functionality, not only looks)

| Pattern | Where |
|---|---|
| Step animation that assembles parts; pause, speed, restart, step back/forward | roverkit, backcountry |
| Hover a list row → isolate that part (rest becomes ghost) / label turns accent | roverkit, spark |
| Click a part → spec card replaces panel, "fitted in step N → go" | roverkit |
| Exploded view toggle (key E) | roverkit, er6, sael lens |
| Render modes shaded / line / x-ray; cutaway with clipping planes | er6, spark |
| Live state table synced to animation (crank angle, valve state) + "stop at each phase" | spark |
| Code panel with line highlight synced to sim/step; flow chart with active node | roverkit, algo-lab |
| Simulator running the same logic as the firmware, same serial output | roverkit |
| Editable world (drag/resize/rotate obstacles, snap with Shift) | roverkit arena |
| Global setting that recomputes all lessons (board, mains voltage, gravity, terrain) | roverkit, how-its-wired, er6 |
| Select in 3D ↔ select in table; camera fly-to; selection brackets + name tag | waretrack |
| One sim loop → KPIs, stepper, ETAs, table stay consistent | waretrack |
| State in URL (query/hash) for shareable views | er6, algo-lab, backcountry |
| Progress in `localStorage`, checklists with counters | roverkit, algo-lab |
| Loader as content (build log with timings) | er6 |
| Lesson chooser grid with kinds and counts; chapter menu with readiness | backcountry, spark |
| Keyboard map for every control (`?` help) | er6, roverkit |
| Lazy per-language text chunks (21 languages) | spark, backcountry, algo-lab |

## 5. Tech choices seen

- Vanilla three.js + Vite (roverkit, er6, spark, backcountry, electronics-101) or React + R3F (warehouse). Author advice: React for growing apps; vanilla works for single-scene guides. Our template is vanilla — keep it.
- three.js r186/r187; NeutralToneMapping; PCF shadows; PMREM RoomEnvironment; `ShaderMaterial`/`onBeforeCompile` for render modes; `clippingPlanes` for cutaways; `Points` for flows; SVG for 2D diagrams.
- Static hosting, no backend.

## 6. Idea-preview flow (from waretrack tutorial + Dilum rules)

1. Write the idea as data first (entities, states, parts list) — the 3D is a view.
2. Make 2–3 **style boards**: a concept image or a quick still per style recipe; user picks.
3. **Greybox**: blockout scene with correct layout, scale and camera; panels with real labels; user confirms.
4. Detail pass to the standard in § 3; then behaviour; then polish (5–10 rounds).
5. If the first look is wrong, restart from the style step — the model keeps its first aesthetic.

## 7. Template options (decision needed)

| Option | What | Cost | Covers |
|---|---|---|---|
| **A. Core + 2 shells** (recommended) | Split our template into `core/` (stage, materials incl. physical + toon, labels/callouts, sceneBuilder, sim interface, i18n-ready text, URL state, progress) + shell 1 **lesson/build** (current template upgraded: step strip, tabbed panel, isolate-on-hover, exploded view, part card) + shell 2 **world/dashboard** (full-bleed world, KPI cards, inspector, table, selection, fly-to, one sim loop). Product tour and drawing-sheet become style recipes + optional modules (render modes, ortho views) on shell 1. | medium-high | build guide, explainer, product tour, dashboard, playground |
| B. Core + 3 shells | A plus a separate **tour/simulator** shell (drawing-sheet layout, render modes, telemetry panels). | high | same, tours look more distinct |
| C. Upgrade current template only | Keep one template; add recipes and modules (isolate, exploded, render modes, dashboard panels) as copy-in snippets. | low-medium | weaker for dashboards |

## How this was collected

- Videos: `yt-dlp -f "b[height<=1080]/bv*[height<=1080]+ba/b" --merge-output-format mp4 --write-info-json -o "_raw/videos/%(id)s.%(ext)s" <x-or-youtube-url>` (X videos download without login).
- Frames: `ffmpeg -ss <t> -i video.mp4 -frames:v 1 -vf "scale=960:-2,format=yuvj420p" -q:v 5 out.jpg` (6 evenly spaced per video).
- X comments: Claude in Chrome (logged-in), scroll the post, expand "Show more", keep author replies + answered questions + replies ≥ 50–80 likes; write summaries, not dumps.
- Sites: Claude in Chrome to test behaviour (click, hover, toggles, keys); `playwright-cli` for 1440 px screenshots (wait 5–18 s for WebGL); `curl` the HTML and JS chunks into `_raw/` and grep for renderer settings and materials.
