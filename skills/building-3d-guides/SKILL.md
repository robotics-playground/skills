---
name: building-3d-guides
description: Use when a user wants an interactive 3D web app that shows a physical product, machine, build or system — a step-by-step build guide (perfboard, PCB, wiring, robot kit, enclosure, parts on a machine), a how-it-works explainer course, a product tour or showcase, a simulator, an ops dashboard or playground with a live 3D world (warehouse, fleet, factory), or a quick visual preview of an idea to confirm with the user. Also use when adding a real machine model (STEP, CAD) to such an app, researching reference apps or videos for one, or publishing it as a Claude artifact link.
---

# Building 3D Guides

## Overview

A 3D guide shows a real thing so a person can build it, understand it, demonstrate it or run it. The references (RoverKit, Spark to Wheels, ER-6, WareTrack and others in `docs/references/3d-guides/` of the skills repo) set the bar: **detailed code-built models, real behaviour, and a style chosen for the product**.

Three rules hold in every mode:

1. **Data first.** Docs and data files are the source of truth; the 3D is one view of them. Tests prove the 3D matches the data.
2. **Detail to the standard** in `references/detail-standard.md`. A plain box where the real part has detail fails.
3. **Behaviour, not only looks.** Every control does one visible thing (`references/behaviour-patterns.md`).

## Pick the mode and the shell

**You choose the layout and the style** from the user's idea and requirements: follow `references/choose-layout-and-style.md` (signals → shell → theme → a 4-line choice block). Do not hand the user a menu; recommend one, give one reason each, and ask only on a tie or when audience and purpose are unknown (then show style boards).

| Mode | Usual shell | Read |
|---|---|---|
| Build guide | `templates/lesson` | `modes.md`, `board-layout.md`, `lesson-writing.md` |
| Explainer course | `templates/lesson` (abstract topic: `templates/iso`) | `modes.md`, `lesson-writing.md` |
| Product tour / simulator | `templates/tour` (one linear visit: `templates/story`) | `modes.md` |
| Ops dashboard / playground | `templates/world` | `modes.md` |
| Idea preview (no design yet) | any, after the gates | `idea-preview.md` |

Styles are themes in `templates/core/src/themes.js` (`?theme=<id>` to preview); what each looks like: `references/style-recipes.md`.

## Templates: 70 % template, 30 % adapt

`templates/core` holds shared modules (stage, materials, selection and isolate, explode, playback, URL state, progress, quality, callouts, CSV). Each shell is a runnable Vite + three.js app with an example. Create a project with:

```bash
node <skill>/templates/scaffold.mjs <lesson|world|tour|story|iso> <project-dir>
cd <project-dir> && npm install && npm test && npm run dev
```

- Keep about 70 % from the shell and core. Do not rewrite a working module only to change its style; change tokens and materials instead.
- Adapt about 30 % to the real use case. Before you start, list the modules you keep, change or drop, and why. Show the list to the user.
- A feature that does not fit is dropped, not faked (no X-ray button without a board).

`templates/README.md` maps the core API and each shell's files.

## Workflow

1. **Collect the data.** Build guide: BOM, pin map, wiring doc (placement and net tables). Other modes: parts list with sizes, entities and states, numbers with sources. If none exist, write them with the user. The app never holds the only copy of a fact.
2. **References** (when the user gives links or the subject is new): `references/reference-research.md`.
3. **Choose layout and style** (`choose-layout-and-style.md`), write the choice block, then **ask first** (below) only what the signals do not answer.
4. **Idea only?** Run the three gates in `references/idea-preview.md` before step 5.
5. **Scaffold** the shell. Confirm the example works before you change it.
6. **Data and tests**: change the data files; make the tests pass; break each test once on purpose and watch it fail (`references/verification.md`).
7. **Models and scenes**: one parameter block per part, every value tagged datasheet / listing / estimate; check each hero object against `detail-standard.md` with a close screenshot.
8. **Behaviour**: the patterns the mode needs (`behaviour-patterns.md`).
9. **Text**: beginner text with key words (`references/lesson-writing.md`).
10. **Machine model** (optional): STEP to GLB, place parts from sub-meshes (`references/machine-model.md`).
11. **Verify** in Chrome (`references/verification.md`).
12. **Publish** only when the user wants a link (`references/publish-artifact.md`).

Build-guide board details: `references/board-layout.md`. Module map and data flow of the lesson shell: `references/architecture.md`.

## Shared contract

1. **Data imported, not copied.** Tests fail when a total, pin, part or config differs from the docs.
2. **Detail standard met** for every hero object; context props at true scale.
3. **Motion from logic** (kinematics, simulation state), not keyframed fakes.
4. **Every fact reachable as text** (panel, table or card), not only in 3D.
5. **Honest numbers**: unit and source on every value; estimates labelled in the UI; open items listed.
6. **Shareable state** in the URL; progress in `localStorage` with try/catch.
7. **Works on a phone**: 390 px without horizontal scroll; a low-quality mode.
8. Mode contract from `references/modes.md`.

## Ask first

- Mode, scope (lessons, parts, sites), language(s), audience.
- Style: only when the choice step ends in a tie; then show 2–3 style boards with your pick first.
- Build guide: box place and facing, size limits, what must stay uncovered; how the CAD model differs from the real machine.
- Licence of any third-party model or asset before it goes into a public build.

On a conflict with geometry or docs: give the numbers and the options, do what the user picks, record the open item in the docs.

## Pitfalls

| Symptom | Fix |
|---|---|
| Generic "Roblox" look | Choose a style recipe first; if the first result is far off, restart from the style gate |
| Model looks like boxes | Check `detail-standard.md`: fasteners, bevels, labels, ≥ 15 named sub-parts |
| Numbers differ between panel and 3D | One state object; panels and scene read it |
| Actors move in small jumps although FPS is high | A fixed-step simulation (e.g. 0.1 s) drawn as-is. Keep the pose before each step and draw a blend by `acc / step` (world shell `poseAt`); a camera that follows must use the same blended pose |
| UI fills up with options | Remove controls the current step does not need |
| Wires through parts | Route on the solder side from the layout table |
| Tube invisible | Drop consecutive duplicate points before `TubeGeometry` |
| Part on the wrong face | Place from sub-mesh boxes; check a screenshot |
| Hash route ignored when scripting | Add `?r=1` before the hash to force a reload |
| WebGL screenshot blank | Wait 5–18 s after load; use a focused tab |
| CSV row has extra columns | Quote fields with commas; the BOM total test catches it |
| Artifact publish refuses `.glb` | Ship base64 `.txt`; the loader falls back to it |

## Done means

`npm test` and `npm run build` pass. Chrome screenshots of every lesson, step, site or view, and of every toggle. Console without errors. 390 px without horizontal scroll. The report separates verified items from estimates the user must measure.
