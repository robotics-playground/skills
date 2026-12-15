# Behaviour patterns

How the reference apps behave. A guide that only looks good is not done: pick the patterns the mode needs and build them.

| Pattern | What the user does → what happens | Modes | Core module |
|---|---|---|---|
| Step playback | Play, pause, speed 0.5/1/2×, back, forward, restart → parts animate into place; current step highlighted and ticked | build, explainer | `playback` |
| Isolate on hover | Hover a part, pin or step row → other parts turn to a translucent ghost; the part stays solid | build, explainer, tour | `selection` |
| Part card | Click a part in 3D → panel shows name, role, specs with sources, "fitted in step N → go", back to the step | build, tour | `selection` |
| Exploded view | Button or key `E` → parts move apart along their explode vectors, and back | build, tour | `explode` |
| Render modes | Shaded / line / x-ray; cutaway with capped clipping planes | tour, explainer | shell |
| Live state table | Numbers behind the animation update every frame (angle, valve open/shut, queue) | explainer, simulator | shell |
| Stop at each phase | Toggle → animation pauses at the end of each phase | explainer | `playback` |
| Code ↔ step sync | Current code lines highlighted for the step or the simulation state; flow chart with the active node | build, explainer | shell |
| Firmware-equivalent simulation | Auto mode runs the same logic as the sketch and prints the same serial lines | build, simulator | shell sim |
| Editable world | Drag, resize, rotate obstacles (Shift snaps); simulation pauses while editing | simulator | shell |
| Global setting | One setting (board, mains voltage, gravity, units) recomputes every lesson and scene | all | shell data |
| Select ↔ table | Click in 3D or a table row → same selection, camera flies, brackets + name tag, inspector fills | dashboard | `selection` |
| One simulation loop | Actors, KPIs, stepper, ETAs and table update from one state | dashboard | shell sim |
| Site / scene switch | Switcher flies the camera to another site or lesson world | dashboard, explainer | stage |
| Shareable view | View state (lesson, step, toggles, mode) in the URL | all | `urlState` |
| Progress | Checklists with counters, done lessons, saved in `localStorage` (try/catch) | build, explainer | `progress` |
| Loader as content | Loader shows a line drawing and a build log with real timings | tour | shell |
| Keyboard map | Every control has a key; `?` shows them all | all | shell |
| Low quality | Adaptive pixel ratio; a switch without shadows and with fewer actors | all | `quality` |
| Languages | Text per language in lazy chunks; layout survives long words | all | shell data |

## Rules

- Each control does one visible thing. Test each one in the browser and take a screenshot.
- Panels and 3D read the same state. Never compute a number twice in two places.
- Every fact shown in 3D can also be reached as text (panel, table or card).
