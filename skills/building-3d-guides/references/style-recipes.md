# Style recipes

Choose the style per product. The same maker used very different looks for a warehouse, a car course and a rover. Pick by subject and audience, then show style boards (`idea-preview.md` gate 1) when the user has not decided.

Each recipe lists: page tokens, fonts, 3D look, floor, labels, and the shell it fits best. Colours are starting points; change them per brand. Never copy a reference's brand colours and logo together.

## Workbench (build guides, kits)
- Page: warm cream `#f6f0e2`, white cards radius 16 px, navy ink `#1d2a44`, amber accent `#f5b82e` for current step and primary button, navy pin chips.
- Fonts: condensed caps for headings (Oswald / Barlow Semi Condensed), condensed body, mono for code.
- 3D: physical materials (acrylic, rubber sheen, clearcoat plastic), RoomEnvironment, Neutral tone mapping, soft shadows.
- Floor: green cutting mat with grid and ruler numbers; parts-layout mat for the BOM step.
- Labels: white chips with dark text on parts; leader dots. Shell: `lesson`.

## Ink toon (hardware lessons, the current default)
- Page: paper with faint grid, navy ink, one orange accent.
- 3D: `MeshToonMaterial` 3-step gradient, ink outlines + edge lines. Shell: `lesson`.

## Cutaway textbook (how things work)
- Page: cream with grid, white cards, dark red accent `#b8322a`, thin red rule under the header.
- 3D: toon + standard metals, clipping-plane cutaways with darker cap faces, particles for air/fuel/gas (blue in, orange burning, red out), leader labels in boxed caps on every part.
- Panel: Overview with an inline SVG diagram, Key parts with part renders, Steps highlighted live, Controls with a live state table. Shell: `lesson`.

## Drawing sheet (vehicles, machines, engineering products)
- Page: beige paper `#ebe4d2`, a double frame with zone letters and numbers, title blocks top and bottom (drawing number, revision, sheet, scale bar).
- Fonts: monospace uppercase, letter-spaced. Square corners, 1 px rules. One orange accent `#e2662a`, olive for mechanisms.
- 3D: render modes shaded / line (paper surfaces + ink edges + hatch) / x-ray (translucent hull, inner parts in accent). Drafting dimensions in 3D (length, clearance, angles). Live orthographic mini views. Shell: `tour`.

## Soft toy world (ops dashboards, logistics, fleets)
- Page: light mode, white cards radius 16 px, large soft shadows, generous padding, Inter-style sans, one royal blue `#2f5bea`, status pills green / amber / orange / grey.
- 3D: white ground, light lavender-blue roads with dashed lanes, flat colours with small bevels, soft shadows and ambient occlusion feel, low-poly round trees, no textures. Blue map pins; blue corner-bracket selection + name tag. Shell: `world`.

## Themed map (outdoor, how-to, field skills)
- Page: parchment with topographic contour lines, dark forest-green rail and tags, orange for the current step, red tags for danger.
- 3D: stylised low-poly props (faceted rocks, logs with bark ridges, plants with many leaves) on the map ground; pines as stacked cones around the edge. Shell: `lesson`.

## Iso SVG (abstract concepts, data structures, protocols)
- No WebGL. Isometric blocks in SVG; hatching marks the active state; coral accent; light and dark themes.
- Use when the subject has no physical shape. Cheap, crisp, prints well. Shell: `lesson` with an SVG stage.

## Dark lab (physics, premium products)
- Page: near-black, glass panels, one glow colour; cinematic key light and bloom.
- 3D: physical materials, emissive accents, slow camera. Shells: `tour` or `world`.

## Choosing quickly

| Subject | First choice | Second choice |
|---|---|---|
| Electronics or robot kit to build | Workbench | Ink toon |
| Machine or process to understand | Cutaway textbook | Drawing sheet |
| Finished vehicle, robot, device | Drawing sheet | Dark lab |
| Fleet, warehouse, factory floor | Soft toy world | Dark lab |
| Outdoor or manual skill | Themed map | Workbench |
| Abstract topic | Iso SVG | Cutaway textbook |
