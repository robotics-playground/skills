# Tour shell: product tour / simulator on a drawing sheet

One hero object on an engineering drawing sheet (references/style-recipes.md "Drawing sheet"; also dark lab and
workbench, switched live): zone frame, title
blocks, floating table panels, render modes shaded / line / x-ray, section view, exploded view, live orthographic
views, drafting dimensions in 3D, live kinematics, a wrist-camera feed and a build-log loader. Every toggle and the
view are in the URL query, so any state can be shared. Shared modules come from core (`@core/...`, see
`../core/README.md` or `src/core/` in a scaffolded project).

The example is the **ARM-4 desk manipulator**: a 4-DOF arm (base yaw, shoulder, elbow, wrist pitch) with a parallel
gripper, wrist camera and status LED ring, on a bench with a cutting mat, a parts tray and three blocks to pick.
Replace it with your product.

## Quick start

```bash
npm install
npm test        # kinematics, trajectory, demo routine, URL state, spec table, 3D pivots vs FK
npm run dev     # http://localhost:5173   (?low=1 low quality)
npm run build   # static site in dist/
npm run style-boards -- --url http://localhost:5173/   # gate 1: one 1440 px shot per theme in docs/preview/
```

## What the user can do

| Action | How |
|---|---|
| Systems | SYSTEMS panel or keys: `P` power, `G` gripper, `C` wrist camera, `L` LED ring, `D` demo routine, `H` home |
| Show | `K` labels, `M` dims, `E` explode, `X` section A-A, `O` hover highlight + spec tooltip |
| Render | `1` shaded, `2` line (paper + ink + hatching), `3` x-ray (inner parts in accent); `F2` low quality |
| Move the arm | click the mat (TCP goes there), drag the ◎ target (Shift: height), arrow keys nudge 10 mm (Shift ↑↓: height). Unreachable targets are rejected with the reason |
| View | `4` iso, `5` front, `6` side, `7` top (orthographic camera, true elevations); `Q` / `R` turn 15°; drag orbit, wheel zoom |
| Run | Space pauses; `[` `]` or the slider set the run speed 0.25–2× |
| Share | the address keeps everything: `?mode=xray&view=side&on=power,dims,explode&speed=1.5&target=180,-40,60` |
| Style | STYLE picker in the top title block, `T`, or `?theme=drawing-sheet\|dark-lab\|workbench`: page, stage light, render-mode colours, bench, mat, dims and gizmo change live; the demo, mode and view keep going |
| Help | `?` shows every key |

## Adapt to your product, in this order

| Step | Files |
|---|---|
| 1. Product data: specs with `datasheet|listing|estimate|decided`, part list (hover specs, masses), joints, workcell | `src/data/product.js` |
| 2. Logic outside rendering: kinematics, motion profiles, routines, the sim class the panels read | `src/sim/*.js`, `test/*.test.js` |
| 3. Model: one builder per stage (the loader times each); `named(ref)` links a part to `PARTS[ref]`; `userData.renderRole` = `shell` / `inner` / `prop` / `keep`; explode vectors; label anchors; section targets | `src/three/armModel.js`, `parts.js`, `workcell.js` |
| 4. Frames: how sim angles map onto pivots (keep `test/frames.test.js` green: the 3D TCP must equal FK) | `src/three/frames.js` |
| 5. Dimensions, reach envelope, per-frame updates (LEDs, cables, blocks, gizmo) | `src/three/dimensions.js`, `tourScene.js` |
| 6. Sheet text: title blocks, drawing number, panel codes, hint line, toggles and keys | `src/data/sheet.js` |
| 7. Panels: rows of SPEC come from `specRows()` (tested against product.js); JOINTS shows the sim telemetry | `src/ui/specRows.js`, `src/ui/panels.js` |
| 8. URL state: add a toggle to `TOGGLES` and handle it in `setToggle()` | `src/state/viewState.js`, `src/main.js` |
| 9. Style: themes offered, sheet tokens, fonts, scene colours (render modes, mini views, bench, mat, dims). `style.css` only reads variables; keep `test/themes.test.js` green (contrast ≥ 4.5:1) | `src/theme.js` |

After step 2, break one test on purpose (change a link length in the IK only) and check that it fails.

## Rules this shell keeps

- Motion comes from the sim: `ArmSim.step()` advances trajectories planned by `planJointMove` (trapezoid, all joints
  finish together, TCP capped at the product's max speed). The model only reads `sim.state`.
- Panels and 3D read the same state; the SPEC table is generated from product.js and tested.
- Material swappers are undone in a fixed order: `selection.restore()` → `modes.set()` → `cutaway.reapply()`.
- Phones (< 820 px): panels collapse into CONTROL / DATA drawers; labels start off.
- `window.__tour` exposes `{ stage, sim, view, modes, cutaway, content, setMode, setView, setToggle, sendTarget }`
  for browser checks (playwright).

## Files

| Path | Job |
|---|---|
| `src/main.js` | Wiring: theme, stage, loader, render modes, section, mini views, selection + hover spec, labels, IK drag, keys, URL, style switch |
| `src/theme.js` | Themes offered (core themes.js + fonts, token fixes, sheet tokens, scene colours); contrast pairs |
| `src/data/product.js` | Specs, servos, geometry, joints, gripper, workcell, parts (single source of truth) |
| `src/data/sheet.js` | Sheet text, panel codes, toggles, render / view buttons, key map |
| `src/sim/kinematics.js` | FK, analytic IK (auto tool pitch), limits, reach check, reach envelope, gravity torque |
| `src/sim/trajectory.js` | Trapezoid profile, stretched profile, synchronised joint move, TCP speed cap |
| `src/sim/demo.js` | Pick-and-place state machine (one command at a time) |
| `src/sim/arm.js` | `ArmSim`: joints, target, gripper with grasp, blocks, demo, telemetry |
| `src/state/viewState.js` | Query-string state parse / format |
| `src/three/armModel.js` | The arm in build stages (base, turntable, shoulder, upper arm, forearm, wrist, cables) |
| `src/three/parts.js` | Servo (tabs, screws, horn, label), link plates, gears, flat 3-wire cable, housing walls |
| `src/three/workcell.js` | Bench, mat texture with place marks, tray, blocks, props, target gizmo |
| `src/three/dimensions.js` | Linear / radius dimensions, dashed rings, text sprites |
| `src/three/tourScene.js` | Builds everything with timings, per-frame updates, LED patterns |
| `src/ui/panels.js`, `loader.js`, `specRows.js` | Sheet DOM, panels, telemetry rendering, loader drawing + build log |

## Licences

three.js: MIT. JetBrains Mono through `@fontsource`: SIL Open Font License. The ARM-4 is an original example design;
servo dimensions are from public shop listings.
