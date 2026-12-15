# Idea preview

Use when the user has an idea but no finished design. The goal is a visual the user can confirm before the full build. Three gates; the user confirms each one.

## 0. Write the idea as data

- List the entities, their states and their numbers (parts with sizes, actors with speeds, steps with times). Put it in `docs/` of the project, the same as a build doc.
- Mark each value: `decided`, `estimate`, `open`.
- The 3D is a view of this data. When the user changes the idea, change the data first.

## Gate 1: style pick

1. Pick 2–3 style recipes from `style-recipes.md` that fit the subject and the audience.
2. For each, make one **style board**: the same small scene (the hero object, one panel, the floor) in that recipe. Render a still at 1440 × 900 with the shell and take a screenshot. If an image-generation tool is available, a concept image is also fine.
3. Show the boards side by side. Ask the user to pick one (multiple-choice question with the images described).
4. If no board is close, make new boards. Do not polish a wrong style: the model keeps its first aesthetic direction, so restart from this gate.

## Gate 2: greybox

1. Build the layout with blocks only: correct sizes, positions, camera, scale, and real panel labels.
2. Grey materials, no detail, but the real UI shell and real data in the panels.
3. Show screenshots of the main views. Ask: layout right? scale right? anything missing or extra?
4. Fix and repeat until the user confirms.

## Gate 3: detail

1. Replace each block with a detailed part to the standard in `detail-standard.md`.
2. Then add behaviour (animation from logic, toggles, simulation).
3. Then polish: 5–10 small rounds, one change each, screenshot after each.

## Rules

- One question per gate. Show pictures, not descriptions.
- Record every decision and open item in the data docs.
- Keep each gate's screenshots in the project (`docs/preview/`), so the user can compare.
