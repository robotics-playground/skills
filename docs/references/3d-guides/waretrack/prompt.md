# WareTrack prompt (as given by the user, word for word)

Author credit in the paste: Jon Karanezi. Source videos: https://www.youtube.com/watch?v=Cv5RSFlfPSM, https://www.youtube.com/watch?v=QtvvVMICqqE

```
Build an interactive web app called "WareTrack": a live logistics and warehouse operations dashboard. The goal: industrial software that doesn't feel like industrial software. It should feel as friendly and polished as a consumer app or a city-builder game.
SCENE (full-bleed background)
- A 3D isometric world rendered in three.js, in a clean, soft, toy-like style: white ground, light lavender-blue roads with dashed lane markings, low-poly round trees, soft ambient occlusion and shadows, no harsh textures.
- Each site is a warehouse/depot with royal-blue corrugated roofs, a logo on the roof, numbered loading-dock doors, pallets of cardboard boxes, blue plastic crates, pallet racking, shipping containers, fences, and yellow-outlined parking/staging bays.
- Animated actors: branded trucks (WareTrack blue, plus carrier fleets like "Bluepeak", "Nordline", "Cargoviva") driving in, reversing into bays, and leaving; yellow forklifts with drivers moving pallets between trucks, staging areas and racks.
- Blue map-pin markers float over points of interest.
- Orbit/pan/zoom with smooth easing; a small vertical control bar (zoom +/−, rotate left/right, reset home).
- Clicking any truck, forklift, bay or building selects it: blue corner-bracket selection box, floating name tag ("TRK-2205 · Unloading"), and the camera eases toward it.
MULTIPLE SITES
- A site switcher in the top bar (e.g. WH-01 Riverside Hub · 78% full · 1/2 docked; Northgate DC; Eastport Cold Chain; WH-04 Southfield Cross-Dock; Westgate Robotics Hub). Each site has its own layout and building type (cold-chain building with rooftop HVAC units, cross-dock with many doors, a robotics hub). Switching flies the camera across the world to that site.
TOP BAR
- Logo, a search field ("Search sites, trucks, forklifts, pallets, shipments…" with a "/" shortcut), the site switcher, a "● Live 09:40" clock, a notification bell with a badge, and a user chip (avatar, "Alex Chen · Operations Manager").
KPI CARDS (top-left, update per site)
- Stock on hand (pallets, delta), Trucks on site (inbound count), On-time delivery % (last 30 days).
CONTEXT INSPECTOR (right panel, changes with the selection)
- Site selected: name, address, status pill (Operational), docked/arriving/staged counts, stock-on-hand progress bar, truck bays busy, outbound today, put-aways today, an inventory list with icons and stock pills (In Stock / Low Stock), and forklift fleet status.
- Truck selected: carrier, ID, driver + plate, status pill and pallet progress (3/6), shipment link, customer, destination, ETA, speed, bay, cargo.
- Forklift selected: ID, model, battery %, current task, operator, hours.
- Bay selected: occupancy and the assigned truck.
BOTTOM-LEFT — Shipment tracking
- A horizontal stepper: Order Confirmed → Picked → Loading 2/6 → In Transit → Delivered, with timestamps/ETAs, plus a shipment card (#SHP-78442, destination, status pill, bay, time left). It follows the selected truck.
BOTTOM-RIGHT — Operations table
- Tabs: Docks 2/2 · Forklifts 1/2 · Trucks 2. Rows show ID, carrier, location (Bay 1 / In 1 / Out 2 / To WH-04), status pills (Loading, Unloading, Docking, Available, En route, At gate) and mini progress bars. Clicking a row selects that object in the 3D scene.
LIVE SIMULATION
- Everything is driven by one simulation loop: trucks arrive, dock, load or unload pallet by pallet, depart; forklifts carry pallets; counters, progress bars, ETAs, steppers and the clock all update in real time and stay consistent between the 3D scene and the panels.
STYLE
- Light mode, white cards with large radius and soft shadows, generous padding, Inter-style sans, one strong royal blue accent with green/amber/orange status pills. Smooth transitions everywhere: camera fly-tos, panels sliding and cross-fading, numbers counting.
```
