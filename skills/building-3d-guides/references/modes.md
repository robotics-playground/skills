# Modes

Pick one mode, or a main mode plus one helper mode. Show the choice to the user before you build.

| Mode | Use when | Input | Shell | Example references |
|---|---|---|---|---|
| **Build guide** | The user will build the thing | BOM, pin map, wiring doc, CAD | `lesson` | roverkit, learn-arduino, the LED dimmer example |
| **Explainer course** | The user wants to understand how something works | a machine, process or concept, one lesson per sub-system | `lesson` | spark-to-wheels, backcountry-101, electronics-101 |
| **Product tour** | A finished product must be shown and demonstrated | product specs, parts, CAD or photos | `tour` | er6-fable-rover, sael.net lens |
| **Simulator** | A mechanism or control logic must be tried | kinematics, firmware logic, physics numbers | `tour` (one object) or `lesson` drive step | er6 kinematics, roverkit drive step, hexapod |
| **Ops dashboard / playground** | Many actors in one world, live state | entities, states, events (data model) | `world` | waretrack |
| **Idea preview** | Only an idea exists | a sentence, a sketch, a list | any shell, after `idea-preview.md` | waretrack tutorial step 0 |

Reference folders are in `docs/references/3d-guides/` of the skills repository.

## Decide the mode

1. Does the user build it with their hands? Yes: build guide.
2. Is it one hero object to show off? Yes: product tour. Must it move by real logic? Add simulator panels.
3. Are there many actors and live numbers? Yes: ops dashboard.
4. Is it a set of separate topics? Yes: explainer course.
5. Is there nothing finished yet? Start with idea preview, then the mode the idea needs.

## Contract per mode (adds to the shared contract in `SKILL.md`)

### Build guide
- Docs are the source of truth (BOM, pin map, placement and net tables). Tests compare the 3D build to the docs.
- Steps in build order. Each step animates its parts into place. Earlier steps stay built.
- Hover a row: isolate that part. Click a part: part card with specs and "fitted in step N".
- Simulation runs the same logic as the firmware and prints the same serial lines.

### Explainer course
- One lesson = one machine or process, 8–12 named parts, each with a label.
- Tabs: Overview, Parts, Steps, Try it (controls). The current phase is highlighted while the animation runs.
- A live state table shows the numbers behind the animation (angle, pressure, valve open or shut).
- Cutaway (clipping planes) when the interesting part is inside.

### Product tour
- One hero object at the standard in `detail-standard.md`, with every system named.
- System toggles (deploy, open, run), render modes (shaded, line, x-ray), exploded view, live orthographic views, spec table.
- View state in the URL, so a view can be shared.

### Simulator
- Control logic in plain functions outside the render loop (portable to firmware).
- Telemetry panel with units; faults the docs warn about can be switched on.
- An editable world when the logic reacts to it (obstacles, terrain, loads).

### Ops dashboard / playground
- Data model first. The 3D world is one view of the data. A table view must also reach every fact.
- One simulation loop updates the world, KPI cards, inspector, stepper and table together.
- Click in 3D or in the table: same selection, camera flies to it, brackets and name tag.
- A low-quality mode (no shadows, fewer actors) for weak computers.
