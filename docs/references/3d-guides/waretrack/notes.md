# WareTrack / Warehouse Digital Twin

- Original: Dilum Sanjaya, X post https://x.com/DilumSanjaya/status/2106426962738880879 (2026-10-03, 25K likes). No public live URL; only videos.
- Videos: YouTube `Cv5RSFlfPSM` (72 s demo) and `QtvvVMICqqE` (313 s re-creation tutorial with 5 prompts) — `video-descriptions.md`, `transcript.md`. Raw MP4 in `_raw/` (not in git).
- Pasted re-creation prompt: `prompt.md`. Comments: `x-posts.md`.
- Frames: `frames/demo/demo_01..24.jpg` (every 3 s), contact sheet `frames/00-contact-demo.jpg`.
- Built with React + React Three Fiber; all assets procedural; data = simulation.

## 1. Archetype

**Ops dashboard / live simulation over a 3D world** ("industrial software that feels like a city-builder game"). Multi-site world; panels are the real product, the 3D is one view of the same data.

## 2. Layout (from frames)

```
┌ logo │ search "Search sites, trucks, forklifts, pallets, shipments… /" │ site switcher [WH-04 Southfield Cross-D… 38 % full · 2/6 docked ▾] │ ● Live 09:42 │ 🔔 │ avatar Alex Chen · Operations Manager ┐
│ KPI cards (top-left, 3): Stock on hand 610 pallets ↑+20 · Trucks on site 2 · On-time delivery 96.2 % ↑+0.4 % │
│                                                                    vertical control bar: + − ⟲ ⟳ ⌂ │ Inspector card (right): kind · site, name, status pill, key-value rows │
│ full-bleed 3D world                                                                                                           │
│ Shipment tracking (bottom-left): stepper Order confirmed → Picked → Loaded → In transit → Unloading 2/6 + shipment card │ Ops table (bottom-right): tabs Docks 4/6 · Forklifts 2/5 · Trucks 4; rows with status pills │
```

- White cards, radius ≈ 16 px, soft large shadows, generous padding. Panels float over the scene; the scene is visible between them.

## 3. Style tokens

- Ground white / very light lavender; roads light lavender-blue with white dashed lanes; **royal blue** accent (#2f5bea-ish) for roofs, pins, selection, primary values. Status pills: green (Unloading, In stock), amber (Low stock, Charging), grey (Available), blue (En route).
- Inter-style sans; numbers large and bold in KPI cards; small grey labels.

## 4. 3D look

- Isometric-feel perspective camera, soft shadows, light ambient occlusion feel, **no textures**: flat colours + small bevels. Low-poly round trees (sphere on stick). Fences as thin posts + rails. Yellow outlined parking/staging bays painted on the ground.
- Selection: blue corner brackets (box made of 8 corner L-shapes) around the object + floating name tag chip ("C1 Free", "FL-11 Loading truck", "TRK-2205 · Unloading").
- Blue map-pin markers over points of interest (staging pallets).

## 5. 3D detail inventory

- Warehouses: royal-blue corrugated roofs (sawtooth on cross-dock), grey ribbed walls, numbered dock doors with blue frames, roll-up doors half open showing pallets inside, logo on the wall/roof, rooftop HVAC units on the cold-chain building, glass office block on one building.
- Trucks: cab + box trailer with carrier livery (WareTrack blue, Nordline green/white, Bluepeak, Cargoviva), wheels with hubs, mirrors, reverse into bays.
- Forklifts: yellow body, black mast and forks, overhead guard, driver figure, carrying a pallet with boxes.
- Pallets: wooden pallet + stacked cardboard boxes with tape lines; blue plastic crate stacks; white wrapped pallets.
- Shipping containers (teal), forklift chargers (C1) with charging state, pallet racking, fences, gates, trees.

## 6. Behaviour and functions (from video + prompt)

- One simulation loop drives everything: trucks arrive, reverse into a bay, are loaded/unloaded pallet by pallet (2/6 …), leave; forklifts shuttle pallets; KPIs, stepper, ETAs, clock and table update live and stay consistent.
- Click any object (truck, forklift, bay, charger, building) → camera eases to it, selection brackets + tag, inspector shows its data (charger: forklift FL-10 battery 85 %, sessions today, energy kWh, charge rate). Inspector has focus (⌖) and close (×).
- Site switcher flies the camera across the world to another site with a different building type (cross-dock, cold chain, robotics hub, DC).
- Ops table rows select the object in 3D; tabs show counts.
- Search with `/` shortcut. Control bar: zoom, rotate left/right, home.

## 7. Prompt method (tutorial `QtvvVMICqqE`)

0. Generate a **concept image** first (image model), attach it to the first prompt.
1. Data model only (types + seed data), no UI.
2. 3D scene from the data (R3F + drei), strategy-game camera with limits, soft shadows; do not change data files.
3. Click to inspect + store (Zustand) with simulated live updates; scene components free of business logic.
4. KPIs, site switcher with camera fly, filters.
5. Review as a senior engineer: bugs, instancing, 60 FPS, build + type check.
Prompt pattern: Context · Goal · Constraints · Output · Verify.

## 8. Copy (pattern) / do not copy

- Copy: data-first architecture (3D is a view); one sim loop → all panels; selection brackets + name tag; fly-to on select and on site switch; KPI cards + inspector + stepper + ops table layout; concept image before code; low-quality mode for weak PCs; keep a plain table path to every fact.
- Do not copy: WareTrack/Dilum branding, exact art.
