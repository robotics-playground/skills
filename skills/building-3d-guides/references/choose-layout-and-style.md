# Choose the layout and the style

You choose. Do not ask the user to pick from a long list. Read the idea and the requirements, score the options below, pick the best layout (shell) and style (theme), and show your choice with one line of reason each. Ask only when two options score the same, or when the user gave no audience or purpose — then show 2–3 style boards (`idea-preview.md` gate 1) with your recommendation first.

## Step 1: read the signals

Write these down from the user's words, files and links. Mark each `given` or `assumed`.

| Signal | Values |
|---|---|
| Purpose | build it · understand it · show it / sell it · run or monitor it · try it (play) · pitch an idea |
| Content shape | one object · one object with many systems · a sequence of steps · many actors in one place · many separate topics · an abstract concept (no physical shape) · a size or time scale |
| Audience | beginner / student · kids · hobby maker · engineer · operator / manager · customer / investor |
| Session | long, self-paced lessons · one 2–5 min visit · always-open screen |
| Data | BOM / pin map · CAD / dimensions · live or simulated entities · numbers and formulas · only text |
| Device | desktop · phone first · old office PC · projector / kiosk |
| Tone and brand | playful · technical · premium · calm / serious · given brand colours |

## Step 2: pick the layout (shell)

| Shell | Pick when | Avoid when |
|---|---|---|
| `lesson` | Purpose = build or understand; content = sequence of steps or separate topics; self-paced | One 2-minute visit; many live actors |
| `tour` | One hero object with systems to toggle; show/sell or engineer audience; simulator of one mechanism | Many topics; beginners who need steps |
| `world` | Many actors in one place; run/monitor/play; operator audience; always-open screen | Single object; no live state |
| `story` | One visit, linear narrative, scroll on phone; show/sell or pitch; size/time scale; "inside X" | Self-paced reference use; heavy controls |
| `iso` | Abstract concept with no physical shape (software, protocols, data, logic); old PCs; print | Real physical objects that need true 3D |

Combine when needed: a build guide whose last step is a simulator = `lesson` + the tour's telemetry panel; a dashboard with a "how it works" tour = `world` + a `story` page. Keep one main shell.

## Step 3: pick the style (theme)

| Theme id | Fits | Audience / tone | Good shells |
|---|---|---|---|
| `ink-toon` | electronics lessons, clear diagrams | beginners, friendly-technical | lesson, iso |
| `workbench` | kits and builds on a bench | makers, beginners | lesson, tour |
| `cutaway-textbook` | how machines/processes work inside | students, curious adults | lesson, story |
| `themed-map` | outdoor, field, site, terrain subjects | beginners, playful | lesson, world |
| `soft-toy` | logistics, fleets, factories, cities | operators, managers, investors; playful but clean | world |
| `drawing-sheet` | vehicles, robots, machines as products | engineers, technical buyers | tour, lesson |
| `dark-lab` | physics, premium hardware, sci-fi, demos | investors, premium, show-off | tour, story, world |
| `iso` (iso shell default) | software, data, protocols | developers, students | iso |

Rules:
- Subject first: a theme whose floor and props match the subject wins (cutting mat for a kit, map for terrain, road and bays for logistics, drawing grid for engineering).
- Audience second: kids → `themed-map` / `soft-toy` with big labels; engineers → `drawing-sheet`; investors → `dark-lab` / `soft-toy`.
- Device: old PC or projector → avoid `dark-lab` bloom and heavy shadows; use `ink-toon`, `soft-toy` with low quality, or `iso`.
- Brand colours given → keep the theme's structure, replace its accent and ink tokens; never mix two themes' floors.
- Calm/serious screens (real control rooms) → plain `soft-toy` without animation extras, or a table-first layout; see the HMI note in `docs/references/3d-guides/waretrack/x-posts.md`.

## Step 4: write the choice

Put this block at the top of the project's `docs/plan.md` and show it to the user:

```
Layout: <shell> — <one reason from the signals>
Style:  <theme id> — <one reason>
Modes:  <main mode> (+ helper mode)
Assumed: <signals you assumed>
```

If the user disagrees, change the line, not the whole plan. If the first rendered result is far from the user's taste, go back to the style step (the model keeps its first look; patching rarely fixes it).

## Examples

| Idea | Layout | Style | Why |
|---|---|---|---|
| "Guide to build my ESP32 weather station" | lesson | workbench | build, steps, maker |
| "Explain how a gearbox works to students" | lesson | cutaway-textbook | understand, inside of a machine |
| "Show our new robot arm to customers at a fair" | story (kiosk) or tour | dark-lab / drawing-sheet | one visit, show; tour if they will click around |
| "Live view of our AMR fleet for the shift lead" | world | soft-toy | many actors, monitor |
| "Teach ROS 2 topics and QoS" | iso | iso | abstract, developers |
| "Survival skills app for teens" | lesson | themed-map | steps, outdoor, playful |
| "Mars rover concept for a hackathon pitch" | tour | drawing-sheet | one hero, technical judges |
