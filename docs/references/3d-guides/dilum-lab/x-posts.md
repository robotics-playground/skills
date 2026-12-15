# Dilum Sanjaya AI Lab: X posts and comments

Source index: https://dilum.dev/lab (60 experiments, each links to one X post). Full list with post ids: `_raw/posts.txt` (not in git) and `notes.md`.
Crawled 2026-12-15 with Chrome (logged-in session). Only the author's replies, the questions he answered, and replies with ≥ 50 likes are kept. Summaries, short quotes.

Warehouse Digital Twin (#02) is in `../waretrack/x-posts.md`.

## Method rules the author repeats (all posts)

- **All 3D is code.** No Blender, no CAD, no downloaded assets. "Some context gets lost between Blender and Three.js" (V8 post). Every mesh is procedural.
- **Mechanics first, then polish.** "not one shot ... get the mechanics working first, usually do another 5-10 prompts to polish things up" (V8). Aesthetic themes are tried after the mechanism works (Skymaster).
- **Movement is computed, not keyframed.** Positions come from math (IK, gait, linkages). "None of the movement is just a simple animation" (WALL-E).
- **Control logic as standalone utility functions**, not inside the three.js render loop or React components. Then the same code ports to Python, C/C++, or Node.js on a Raspberry Pi (Hexapod).
- **Real part sizes.** Give the model the servo dimensions, so the robot has real proportions and clearance (Hexapod).
- **Video as reference.** The model can read a YouTube video (frames per second) to copy a real mechanism. Without the video it made generic landing gear (Skymaster).
- **Pick an aesthetic first.** Generic requests give a generic look; reference games/products you like and tweak (Warehouse).
- **No single magic prompt.** Prompts depend on the previous model answer; he shares the idea + what to watch for, not one prompt.
- Start small to learn what the model can do; it saves time and tokens later.

## Per post

### #22 Hexapod (Vibe Coding Robotics part 13) — https://x.com/DilumSanjaya/status/2080335531108716750
- Hexapod simulator; IK and gait algorithms written from scratch (the first version used a library). Second version with real servo placement, first-pass result.
- Hardware path: same IK/gait math runs on the robot; Raspberry Pi + Node.js + GPIO preferred over Arduino; Arduino needs a C/C++ port.
- Ships demos without polish of responsiveness/performance/code quality; core idea first.

### #14 WALL-E Reimagined — https://x.com/DilumSanjaya/status/2106790433376662015
- "Vibe designing robots": every part generated in code; positions calculated mathematically.
- Series plan: (a) industrial robots useful for real automation, (b) sci-fi robots that are "mechanically correct-ish".
- Earlier WALL-E (#51) is more lore-accurate but harder to use. Related: Microduck (open-source data), Dune sandworm robots, Batpod.

### #09 V8 Engine — https://x.com/DilumSanjaya/status/2096280244663775423
- "highly detailed, interactive visualization of a V8 engine" (GPT-6 Astra). 12K likes.
- Others in replies built the same for a gas turbine, a manufacturing floor, gas flow through a machine. Good use cases for the tour mode.
- One user failed to model an apartment from photos and drawings; author says detail comes from iteration, not the model alone.

### #10 Skymaster Landing Gear — https://x.com/DilumSanjaya/status/2096642895134752922
- Cessna 337 retracting gear mechanism, built from a YouTube video reference. No CAD; a three.js app.
- Mechanism mostly right in the first result; aesthetics took longer (tried several themes).

### #13 Tank Schematics — https://x.com/DilumSanjaya/status/2092293934844346660
- 2D schematic view that turns into the 3D model (Kimi K3 beat Opus 5 here). Tank fully generated in code; easy to swap for another object.
- Goal: robots designed by the model must also come with accurate schematics, and look good (separate materials demo).
- **Prompt tip**: say "blueprint" or "schematic view", and "implement it with post-processing and shaders". Otherwise models only add lines to three.js objects, which looks weak.

### #53 Collaborative Arms — https://x.com/DilumSanjaya/status/2102806161728885145
- Two robot arms assemble an engine part; Opus 5.5 plans and coordinates the steps. Kinematic planner only, not physics; end effectors sometimes clip.
- Method: upload a robot arm model, describe the part, ask the model to split the task into steps and coordinate both arms.
- Real use needs MuJoCo validation (dynamics, actuator limits, torque, friction, contact).

### #03 Cozy Game — https://x.com/DilumSanjaya/status/2089033113460727968
- Village economy game, 5 hours with Opus 5. First prompt: theme + "create a UI that matches the cozy feel". Then a few changes per prompt.
- **Author's 7 rules for the look (all assets in code):**
  1. Overall feel beats single-asset detail; most assets are primitives.
  2. Hide primitive look with clever details (hats on villagers suggest a detailed model). Came from a later polish pass.
  3. Small ambient animations (animals, birds, breeze): slow, random triggers, not constant loops; do not overdo.
  4. `InstancedMesh` for big worlds; keep interactive items as normal meshes (trees near villages are not instanced).
  5. Colour palette (background, trees, buildings) sets the mood. If the first result is not close to the target look, **start over** — the model keeps the first aesthetic direction.
  6. Code-generated audio is weak for ambience; fine for simple effects.
  7. Ask for the UI in the **first** prompt; later remove UI bloat the model adds.
- Uses a design image up front for UI demos when the target is known; for games iterates from a simple prompt.
- No boilerplate; sometimes clones an earlier project and tells the model to copy the basics.
- three.js is better than Blender MCP for deciding what looks nice, because you interact and give feedback in real time.

### #56 Vibe Coding Robotics part 10 (gripper camera) — https://x.com/DilumSanjaya/status/2037935238421291225
- Secondary camera focused on the gripper (picture-in-picture). Design image from an image model, code from an LLM.
- When mechanisms get too complex for three.js primitives: generate CAD scripts (FreeCAD, OpenSCAD) → models → import into three.js. Claude gave the most consistent CAD scripts.
- Series explores what LLMs build without ROS.
