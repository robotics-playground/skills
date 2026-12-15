# World shell: ops dashboard / playground over a live 3D world

Full-bleed 3D world in the soft toy style (also dark lab and themed map, switched live), with KPI cards, an inspector, a job tracker and an ops table, all fed by
**one deterministic simulation**. Vite + three.js, vanilla JS. Shared modules come from core (`@core/...`, see
`../core/README.md` or `src/core/` in a scaffolded project).

The example is **Fleet Floor**: an AMR fleet on two sites of one factory. Assembly Hall A (racks, three pick
stations, a conveyor) and Parts Store B (dense racks, an outbound bay). Five plus four tote AMRs, a tugger with three
carts on the yard road between the sites, five chargers. Replace it with your world.

## Quick start

```bash
npm install
npm test        # map, path finding, simulation, KPI and search checks
npm run dev     # http://localhost:5173  (?low=1 low quality, ?seed=demo another run)
npm run build   # static site in dist/
npm run style-boards -- --url http://localhost:5173/   # gate 1: one 1440 px shot per theme in docs/preview/
```

## What the user can do

| Action | How |
|---|---|
| Select anything | click a robot, rack, station, bay, charger or conveyor in 3D, a table row, a search result, an inspector link or an alert: same selection, brackets + name tag, camera flies there (and follows a robot until you drag) |
| Switch site | site switcher (stock %, robots active) or `1` / `2`: the camera flies across the yard |
| Search | `/`, then type an id, a name or a word (`A-03`, `rack b7`, `tugger`, `J-0042`); arrows + Enter |
| Watch a job | tracker: Assigned → To pick → Picked → To drop → Done, with times and ETAs; map pins on pick and drop; route dots |
| Run the simulation | pause `Space`, speed `.` (1× 2× 4×) |
| Camera | drag to pan, right-drag to orbit, scroll, `Q` / `R`, `WASD`, `+` / `−`, `H` home, `F` fly to selection; control bar |
| Low quality | `L`, the bar button, or `?low=1`: no shadows, a third of the trees, bushes and yard cartons |
| Visual style | STYLE picker in the top bar, `T`, or `?theme=soft-toy\|dark-lab\|themed-map`: page, 3D look and palette switch live; the simulation, camera, site, selection and follow stay |
| Share a view | the address keeps site and selection: `#B&sel=robot:B-02` |
| Keys | `?` |

## How it is built

```
src/data/model.js       the world: MAP (one character per cell), SITES, ZONES, ROBOTS, RULES. JSDoc types. No logic.
src/sim/grid.js         lane graph from the map (one-way lanes, crossings, spurs, road) and A* with turn cost
src/sim/fleetSim.js     THE simulation loop: createWorld, createState(seed), advance(seconds) -> fixed steps
src/sim/selectors.js    deriveView(): KPIs, table rows, tracker steps. Computed once per UI tick; every panel reads it
src/sim/search.js       search index + ranking
src/theme.js            themes offered (core themes.js + fonts, token fixes, pill colours, floor); contrast pairs
src/three/palette.js    3D colours per theme (PALETTES); usePalette(id) before a rebuild
src/three/parts/*.js    amr, tugger + carts, facilities (rack, station, charger, staging, conveyor), building, yard
src/three/worldScene.js builds the scene from the model, sync(state) every frame; no business logic
src/ui/*.js             top bar, KPI cards, inspector, tracker, ops table, DOM helpers and project icons
src/main.js             wiring: stage, selection, URL, keys, follow camera, frame loop
src/style.css           page tokens (light mode, white cards radius 16, one accent, status pills) and layout
test/                   model, sim, views (KPIs + search) and core seeded random
```

Data flow: `model` → `fleetSim` (state) → `selectors.deriveView` → panels; `state` → `worldScene.sync` → 3D.
The 3D never decides anything; the panels never compute a number the view did not give them.

### Simulation rules (fleetSim.js)

- Fixed step `RULES.step` (0.1 s), seeded RNG kept in `state.rng` (core `seededRandom.js`): same seed + same steps = same
  state. `advance()` turns frame time into whole steps, so frame rate never changes the result.
- Jobs are pulled by demand, so queues stay bounded: each pick station keeps 2 totes on hand or on the way (rack → station),
  bay A is put away into the emptiest rack, bay B is topped up for the tugger, the tugger runs a kit of 6 when bay B has
  one and bay A has room. Supplier totes arrive in site B racks.
- Paths: A* on the one-way lane graph; spurs (chargers, parking) are entered only as a goal.
- Traffic: a robot reserves up to 2 cells ahead; a cell held by another robot stops it (this is the intersection rule).
  After `replanAfter` seconds blocked it looks for another way where the lanes give a choice.
- Driving: accelerate, brake to stop at corners and at the end of the reserved cells, turn in place.
- Energy: drain per metre and while working; after a job below `battery.low` the robot goes to a free charger (or waits at
  home); idle robots below `battery.opportunity` charge too. Chargers count sessions and kWh. Rates are compressed so a
  session fits in about a minute.

## Adapt to your project, in this order

| Step | Change | Files |
|---|---|---|
| 1. Data model | your sites, map (lanes, zones), zone list, robots or other actors, rules | `src/data/model.js`; keep `test/model.test.js` green (letters match zones, access cells touch zones, lanes strongly connected) |
| 2. Sim rules | job types and where demand comes from, dwell times, energy, what counts as on time | `src/sim/fleetSim.js`, `RULES` |
| 3. Panel fields | statuses and pills, KPI formulas, table columns, inspector rows per kind, tracker steps | `src/sim/selectors.js`, `src/ui/panels.js` |
| 4. Scene parts | one builder per actor and fixed item, at the detail standard (`references/detail-standard.md`) | `src/three/parts/*.js`, `src/three/worldScene.js` |
| 5. Style | themes offered, shell tokens, fonts (bundle them in `src/main.js`); one 3D palette per theme. `style.css` only reads variables | `src/theme.js`, `src/three/palette.js` |
| 6. Texts | logo, user chip, site names, keyboard help | `index.html`, `src/ui/topbar.js`, `src/main.js` |

After step 2, break one rule on purpose (let a robot enter a reserved cell, add 1 to a KPI) and check that a test fails.

## Tests

`npm test` runs: themes (every token and palette key, text contrast ≥ 4.5:1 incl. pills); map checks; one-way path finding; determinism (same seed, frame-rate independence, cloned state);
one simulated hour: no two robots hold a cell or come closer than a cell, reservation table consistent, battery never
below 0 (and above 5 %), charging raises the battery, every job done within 300 s, stock conserved; KPIs equal a fresh
recomputation from raw state and agree with table rows; search ranking.

## Model detail

AMR: 30+ named sub-parts (chassis, skirt, side panels with logo and ID decals, seams, bumpers, depth camera, headlights,
status light ring, lift column and deck with pads, lidar base / housing / window / index mark, e-stop collar and button,
antenna, drive wheels with tyres, hubs and spokes, four casters with forks, charging contacts, tote with handle slots),
materials plastic, rubber, metal, gold, paint. Racks: uprights, bracing, base plates, beams, wire decks, totes with
openings and handle slots (all instanced inside the clickable rack). Pick station: bench, shelf, legs, monitor with screen,
light curtain posts with a status strip, pick-to-light bar, mat, operator, sign. Charger: housing, stripe, contact plates,
status LED, display, bollards, conduit. Conveyor: rails, guides, instanced legs and rollers, drive motor, chute, cartons.

## Notes

- `window.fleetFloor` exposes `{ state, world, app, select, setSite, stage, switchTheme, theme, scene }` for browser checks. Remove it if you like.
- Themes: a switch rebuilds the world (materials are picked at build time) and keeps the camera. Dark lab = unlit
  lane lines, bay outlines and windows, status halos under robots, ACES tone mapping; no bloom pass (cost). Themed map
  hides the yard ground and shows the core topo floor; a shadow-catcher ground keeps the shadows.
- The world is wide; the shadow camera is fitted to the current site (`fitSun` in `main.js`) so shadows stay sharp.
