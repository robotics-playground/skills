# 3D detail standard

The reference apps build every model in code (no Blender, no CAD import) and still look real. This page says what "detailed enough" means. Check each hero object against it before you call a scene done.

## Minimum per hero object

- **15 or more named sub-parts**, each its own object with its real name (hover label = reference + value + role).
- **Real dimensions** in mm from a datasheet or listing, tagged `// (datasheet)`, `// (listing)` or `// (estimate)`.
- **Fasteners modelled**: screw heads, nuts, standoffs, rivets, clips — where the real object has them.
- **Bevelled edges** on plates and housings (`ExtrudeGeometry` bevel 0.03–0.09 of the part size; `RoundedBoxGeometry` for boxes).
- **3 or more material types** chosen by physics (see below).
- **At least one label or decal**: silkscreen, logo, numbers, warning sign, ruler marks.
- **One isolate or exploded view** that shows how the parts fit together.

## Secondary detail checklist

Pick what the real object has: seams and panel lines · vents and slots · connectors, headers and pins · cables with real colours, routed, with slack · treads and knurls · hinges and pivots with bolts · handles and grips · glass with frames · indicator lights · cut-outs and mounting holes · springs · gears with real tooth counts.

## Materials

| Material | Settings that work |
|---|---|
| Plastic housing | `MeshPhysicalMaterial` roughness 0.4–0.6, clearcoat 0.2–0.35 |
| Rubber (tyres, grips) | roughness 0.7, sheen 0.4–0.5, generated roughness map for tread |
| Acrylic / glass | transparent, opacity 0.15–0.3, clearcoat 1, envMapIntensity ≈ 1.8, `depthWrite: false`, plus a tinted edge material |
| Metal fasteners, shafts | metalness 0.8–1, roughness 0.25–0.4 |
| PCB | green/blue solder mask, gold or silver pads, white silkscreen texture from a canvas |
| Drawn look | `MeshToonMaterial` with a 3-step gradient map + ink edges |

Light: `RoomEnvironment` through `PMREMGenerator` as `scene.environment` (intensity ≈ 0.75), a hemisphere light, one shadow-casting key light. Tone mapping: Neutral (or ACES for a filmic look).

## Context

- Put the hero on a floor that tells the story: cutting mat (build), arena (simulator), map or terrain (outdoor), road and bays (logistics), drawing grid (engineering).
- Add 3–6 context props at true scale (tools, boxes, trees, a mug). They sell size.

## Motion

- Movement comes from logic: kinematics, IK, gait, the simulation state. No keyframed fakes.
- Ambient motion (birds, breeze, idle machines) is slow and random, not a constant loop.

## Performance

- `InstancedMesh` for repeated items (leaves, bolts, boxes). Keep items the user can click as normal meshes.
- Build geometry once and cache it (`WeakMap` by parameters).
- Adaptive pixel ratio; a low-quality mode without shadows.
- One code chunk per lesson or world when there are many.

## Check

Take a close screenshot of each hero object at 1440 px. Ask: would a person who owns the real thing recognise every part? If a part is a plain box where the real one has detail, it fails.
