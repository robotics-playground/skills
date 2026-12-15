# ER-6 Terrain Explorer (fable-rover)

- URL: https://fable-rover.vercel.app/ — state lives in the query string: `?terrain=dunes&view=side&mode=xray&on=explode,labels`
- Author: Dilum Sanjaya. X post: https://x.com/DilumSanjaya/status/2120561077385867663 (2026-11-11). PromptShipped page: https://www.promptshipped.com/app/er-6-terrain-explorer-mars-rover-simulator-built-with-claude (prompt not shared).
- Built with Claude Fable 5.2 + three.js r186. Prompt idea (author): "design a vehicle with rocker-bogie suspension … then simulate it driving over the kinds of terrain you'd find on other worlds."
- Taken 2026-12-15. Screenshots: `screenshots/01-iso-shaded`, `02-xray`, `03-line-explode`, `04-dunes-side`, `05-top-labels` (1440 px). Bundle in `_raw/`.

## 1. Archetype

**Simulator / product showcase as an engineering drawing sheet.** No lessons. One hero object, many systems to toggle, live telemetry.

## 2. Layout

- Whole page is a **drawing sheet**: double border, grid zone letters/numbers (1–8, A–D) on the frame, title block top bar (`EXPLORATION VEHICLE // ROVER-6 · DWG VX-226 · ISOMETRIC VIEW · REV C · SHEET 1 OF 2 · ? HELP`), title block bottom (`PLAN — GENERAL ARRANGEMENT · SCALE 1:20` + scale bar, `ER-6 // TERRAIN EXPLORER`).
- 3D scene full-bleed inside the sheet. Floating panels styled as drawing tables, each with a code (`S-01`, `O-02`, `T-02`, `K-04`):
  - Left: SYSTEMS // CONTROL (toggles with key letters, state text), SHOW (labels, hazards, dims, explode, hover highlight + spec), RENDER (shaded / line / x-ray), POINT TURN 360°. Below: ORTHOGRAPHIC // LIVE (front, side, top mini views with dimensions).
  - Right: VEHICLE ID spec table (crew, payload, length, mass, power, max speed, sites visited, odometer), TERRAIN PROFILE (9 terrains + autonomous mode + next waypoint, physics line `MARS · g 3.71 · μ 0.80`), SUSPENSION // KINEMATICS (live linkage drawing + angles, slip, grip, tip margin, belly gap, wheel load bars).
  - Bottom bar: VIEW (iso, front, side, top, rear), SOL time (−1H, 10:03, +1H), DRIVE (stop + speed slider, km/h).
  - Hint line over the scene: "DRAG · ORBIT  WHEEL · ZOOM  DBL-CLICK GROUND · SEND IT THERE  W/S/A/D · DRIVE  ? · EVERY CONTROL".
- Top-left of scene: live camera text `AZ 310° · EL 20° · R 9.3 M · MODE: SHADED · SUN 56° · 506 W/M²`.

## 3. Style tokens

- Paper beige background (#e9e2d0-ish), dark ink lines, **one orange accent** (#e2662a-ish) for active toggles and highlights, olive green for the linkage.
- Monospace / technical uppercase type everywhere, letter-spaced. Thin 1 px rules, square corners.
- Terrain drawn as paper-coloured shaded mesh plus orange contour/hatch lines; distant boulders as wireframe contour domes.

## 4. 3D look

- three.js r186, procedural geometry, `InstancedMesh` (19 uses) for rocks/terrain items, custom `ShaderMaterial` (16) and `onBeforeCompile` patches (6) for the 3 render modes (shaded, line, x-ray). Edges via `EdgesGeometry`/`LineSegments`. PMREM `fromScene` environment, fog.
- **Shaded mode**: flat-ish toon/PBR mix, white + black + orange livery, olive rocker-bogie arms, chunky airless tyres with orange rims, cast shadow.
- **Line mode**: paper-white surfaces with ink edges and hatching (technical illustration).
- **X-ray mode**: translucent hull showing internal parts in orange, black edges.
- Dimension lines in 3D (overall length 3935, clearance 410, approach 58°, departure 66°) drawn as drafting annotations.
- Tyre tracks left in the sand.

## 5. 3D detail inventory

- Cabin with tinted glass, roof light bar, grille slots, tow hooks, front winch, hazard triangle decal.
- Rocker-bogie: two arms per side, pivot hubs with bolts, differential bar across the body.
- Mast with lidar head and camera, two cylindrical radiators/RTG tubes with orange caps, roof radiator panel (deployable), solar wings (deployable), scout rotorcraft (docks/undocks), floodlights.
- Six airless wheels with deep tread blocks and spoke hubs.
- Payload bays with panel seams and latches.

## 6. Behaviour and functions (tested)

- **Loader as a drawing**: a plotting sheet with a line drawing of the rover, a build log listing each build stage with its real time (`SCRIPT MODULES 618 ms`, `HULL · CABIN · PAYLOAD BAYS 53 ms`, `ROCKER-BOGIE LINKAGE ×2 42 ms`, `SHADERS · 3 RENDER MODES …`), and a % bar. Takes 10–20 s.
- Autonomous mode on by default: the rover plans to waypoints, avoids hazards; the hazard overlay shows what it has seen and ruled out, its route and waypoint.
- Double-click the ground → rover drives there. WASD manual drive. Point turn 360°.
- Systems toggles animate parts (radiator deploys, solar wings unfold, rotorcraft lifts off). Each has a key letter.
- Render mode switch (shaded/line/x-ray), explode toggle, labels, dims, hover highlight with spec.
- Terrain switch rebuilds the terrain with new physics (lunar 1/6 g). Live suspension panel updates every frame.
- Sun time ±1 h changes lighting.
- All toggles reflected in the URL query → shareable states.
- `?` opens the every-control help.

## 7. Copy (pattern) / do not copy

- Copy: drawing-sheet frame as the UI theme for engineering products; build-log loader; render modes shaded/line/x-ray; live orthographic mini views; live kinematics panel; URL-encoded view state; drafting dimensions in 3D; systems toggles with key letters.
- Do not copy: ER-6 name, logo, drawing numbers, the vehicle design.
