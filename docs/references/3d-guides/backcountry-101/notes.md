# Backcountry 101 — survival skills step by step in 3D

- URL: https://backcountry-101.vercel.app/ (route `?lesson=fire`, `?lesson=kit`, `?lesson=forage`, …)
- Author: Dilum Sanjaya. PromptShipped: https://www.promptshipped.com/app/backcountry-101-learn-survival-skills-built-with-claude. Built with Opus 5.5. three.js r186.
- Taken 2026-12-15. Screenshots: `screenshots/fire|kit|forage-1440.jpg`. Bundle in `_raw/` (19 `world-*.js` chunks = one per lesson, 19 `thumbs-*.js`, one chunk per language).
- **Shows the pattern works outside engineering**: any physical how-to can be a 3D lesson.

## 1. Archetype

**Step-by-step lesson guide + explore card sets.** 19 lessons in groups (fire, water, shelter, navigation, food, wildlife, safety). Two lesson kinds:
- STEP BY STEP (e.g. Making fire: 6 stages × 4 steps; stages: gather materials, prepare fire ring, build the fire, light it, keep it going, put it out).
- EXPLORE (card sets: edible or poisonous plants, deadly mushrooms, pack a survival kit): click an item to learn it.

## 2. Layout

```
┌ left icon rail (home, lessons, navigation, kit, plants, …, language) ┐
│ logo "BACKCOUNTRY 101 · LEARN · PRACTICE · PREPARE"   [⟲ (i) ⟳ ⏮ ⏸ 1×]  [📖 FIRE BASICS ▬▬ 2/6]  [X designed by] │
│                                                                                                        │
│   full-bleed 3D scene on a topographic-map ground          ┌ panel: INSTRUCTIONS · EXPLANATION · TIPS ┐│
│   (contour lines, little pine trees, rocks)                 │ H1 "BUILD A CAMPFIRE"  ⤢                 ││
│   floating dark-green label tags with leader to a dot       │ one-line goal                            ││
│                                                             │ step list with icons, ✓ done, current    ││
│                                                             │ highlighted in orange with ›             ││
│ "LESSON: MAKING FIRE ▾"                                                                              │
│ [1. Gather materials ✓] [2. Prepare fire ring ✓] [3. Build the fire ›] [4. Light it] [5. Keep it going] [6. Put it out]  ‹ › │
```

- Lesson chooser modal (key `L`): grid of cards with rendered thumbnail, badge STEP BY STEP / EXPLORE / CURRENT, title, "Shelter · 6 stages · 15 steps", filter chips by group with counts, language select.
- Explore lessons swap the panel tabs to IDENTIFY · EXPLANATION · TIPS and show an item grid with (?) buttons.

## 3. Style tokens

- Parchment / topographic map (#efe6cf-ish) with brown contour lines, dark forest-green rail and label tags, **orange accent** for current stage/step, green check marks, red tags for danger ("DO NOT EAT").
- Fonts: condensed uppercase headings, clean sans body. Small illustrated icons per step.

## 4. 3D look

- Stylised, hand-painted feel without textures: chunky low-poly rocks (faceted, flat-ish shading), wood logs with bark ridges and end-grain rings, sticks, tinder nest as a tangle of thin tubes, enamel pot and mug, matchbox with printed flame, survival knife with paracord loop.
- Soft shadows on the map ground, pines as stacked cones around the scene edge, plants with many individual leaves and berries (instanced).
- `InstancedMesh` for leaves/berries/sticks; `Points` for sparks/smoke/embers; PMREM environment.

## 5. 3D detail inventory

- Fire lesson: split logs, kindling of three sizes, tinder bundle, stone ring of ~14 irregular stones, teepee of sticks, pot of water, mug, matchbox, knife.
- Kit lesson: groundsheet with stitched edge, map with compass, notebook, pencil, water bottle, steel cup, ferro rod, cotton balls, first-aid case, duct tape, headlamp, whistle, mirror, emergency blanket, paracord, knife. Group tags (SHELTER 3 ITEMS, FIRE 2 ITEMS …).
- Foraging lesson: basket with woven strips full of berries, blackberry and blueberry branches with serrated leaves, dandelion flower + seed head, red baneberry, deadly nightshade with purple flowers.

## 6. Behaviour and functions (tested)

- Each stage is an **animated sequence**: steps play in order (sticks fly in, stones placed, teepee built), the current step is highlighted in the panel and its label tag points at the part in 3D. Steps tick ✓ automatically as the animation passes them.
- Playback toolbar: restart lesson, (i) info, step back/forward, previous stage, pause/play, speed `1×`.
- Stage cards at the bottom: click any stage; ✓ on completed stages; header progress "FIRE BASICS 2/6".
- Tabs: Instructions (steps), Explanation (why it works), Tips. Expand ⤢ for a bigger panel.
- Explore lessons: click an item or its card → camera focuses that item, panel explains it; items marked edible ✓ / poisonous ✗ on their cards.
- Lessons lazy-load: one world chunk per lesson, thumbnails generated per lesson, translations per language.

## 7. Copy (pattern) / do not copy

- Copy: themed ground (topographic map) that matches the subject; animated stage → step sequence with auto-ticking; playback toolbar; lesson chooser grid with kinds and counts; explore/card-set lesson type; per-lesson code-split worlds.
- Do not copy: name, logo, map art, texts.
