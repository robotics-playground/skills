# Real machine model

## Convert once

`npm run machine-model -- path/to/machine.step` runs `tools/convert-step.mjs`:

1. `occt-import-js` reads the STEP into meshes (mm; linear deflection 0.002 of the bounding box; angular deflection 0.6 rad).
2. `@gltf-transform` runs `dedup, weld, simplify (meshoptimizer, ratio 0.25, error 0.002), prune, quantize, meshopt`. Example: a 26 MB STEP gave a 1.6 MB GLB.
3. It writes `public/models/machine.glb` and `machine-parts.json` (every mesh name with its bounding box).

Keep STEP and GLB out of git when their licence or size requires it (`public/models/` is in `.gitignore`). The lesson must still load without them: the template then shows a placeholder.

## Find the frame axes

Use named parts (frame profiles, motors, display, feet) to find which axis is up, which side is the front, and which is left. Write the result as a comment at the top of `machineScene.js`, for example `mm, Y up, front = −X, left = −Z`.

## Place parts from sub-meshes

- Read the meshes of one part (motor, bracket, panel) from `machine-parts.json`, not the assembly box. The assembly box includes shafts, pulleys and cables, and gives the wrong face.
- Identify a face by what is on it. Example: the rear face of a motor has the connector and the screw heads; the front face has the shaft.
- Put each placement in a constant block, with the face it sits on and the source (`sub-mesh`, `estimate`, `measured`).
- Take a screenshot of every placement and show it to the user. Wrong-face errors show only on a screenshot.
- Report conflicts with numbers, for example "box overlaps the heatsink at x 85–115 mm". Give options; do what the user picks.

## Cables

- Route cables along the frame with waypoints. Keep them clear of moving parts.
- Show the length on hover: route length, plus a loop for moving axes, plus the spare that the docs state.

## Load

`GLTFLoader` + `MeshoptDecoder`. Recolour meshes by name rules with toon materials (`COLOR_RULES` in `machineModel.js`). Set the camera azimuth so the mounted parts face the viewer.
