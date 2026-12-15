# Algo Lab (byte-sized-algorithms) — data structures and algorithms step by step

- URL: https://byte-sized-algorithms.vercel.app/ — routes `#/<lesson-id>/<step>`, e.g. `#/big-o/1`, `#/breadth-first-search/3`.
- Author: Dilum Sanjaya. PromptShipped: https://www.promptshipped.com/app/algo-lab-data-structures-and-algorithms-built-with-claude. Built with Opus 5.5.
- Taken 2026-12-15. Screenshots: `screenshots/big-o-1|big-o-5|bfs-3|bfs-5|graph-repr-2-1440.jpg`. Bundle in `_raw/`.

## 1. Archetype

**Concept explainer course with step-through diagrams.** 86 lessons in 14 chapters (foundations → hard problems). No WebGL: the "3D" is **isometric SVG** (0 canvas, ~140 SVG elements). Shows that a 2.5D look can be enough for abstract topics, and it is light and crisp.

## 2. Layout

```
┌ logo "Algo Lab" │ [Learn] Practice  Cheatsheets  Challenges  Progress │ search ⌘K │ 🌐 EN │ ☾ │ X designed by ┐
├ course tree (chapters, lesson count, 0/13 done) ┬ lesson title + chapter badge + iso icon ┬ STEP 3 / 5  [STEP|CONCEPT|PROBLEM|GROW] ┤
│                                                 │ isometric diagram on a grid (big card)  │ step title + 2 short paragraphs           │
│                                                 │                                         │ NOTICE box (optional)                     │
│                                                 │ IN THIS LESSON: numbered stepper with   │ ← Back   [Next: <next step title> →]      │
│                                                 │ step names, ←/→ "to step", Step 3 of 5  │ Pseudocode card (dark), active lines lit  │
│ Progress 0 / 86                                 │                                         │ live state card (Queue / Finished chips)  │
```

## 3. Style tokens

- Warm off-white paper, isometric grid lines faint, **coral/terracotta accent** (#e0614a-ish) for current item, buttons and hatched faces; near-black ink outlines; white cube tops.
- Hatched (diagonal stripe) side faces mark "active/visited" blocks; plain faces = idle.
- Clean geometric sans (Inter-like), small uppercase labels; dark code card with line numbers. Light and dark themes (dark: charcoal background, same coral).

## 4. "3D" look

- Isometric blocks (cube tops + two side faces) drawn in SVG; stacks of small cubes show counts (Big-O staircase: O(1), O(log n), O(n), O(n²) as blocks of growing step counts).
- Graph nodes as labelled iso cubes; edges as lines; visited path in coral; distance badges above nodes; ring halo on the current node.
- Chapter icon: small iso illustration per chapter.

## 5. Behaviour and functions (tested)

- Each lesson is a sequence of 4–7 **steps**; Next button names the next step ("Next: Double the input"). Diagram **animates between steps** (blocks grow, nodes light up). ←/→ keys move steps.
- Step kind tag: CONCEPT, GROW, STEP, PROBLEM.
- **Pseudocode card highlights the lines** that the current step runs.
- **Live state card** matches the algorithm state: queue chips "C D E" with front marked, "Finished A B"; Big-O "Steps taken" table updates with n.
- Course tree with per-chapter progress; total progress bar; `localStorage` `algolab:recent`.
- Search topics (⌘K), language menu (21 languages), dark mode toggle.
- Practice / Cheatsheets / Challenges: "coming soon" toast for Practice.

## 6. Copy (pattern) / do not copy

- Copy: step stepper with named steps and "Next: <name>"; code-line highlight synced to the step; live data-structure state card; iso-SVG mode for abstract topics (cheap, crisp, prints well); hatching to mark state; step-kind tags.
- Do not copy: name, logo, the coral palette as-is, lesson texts.
