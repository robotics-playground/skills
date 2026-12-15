# Lesson writing

The reader is a beginner who will build the thing. Use short words and short sentences, one idea per sentence.

## Per lesson

- **Intro**: 2–3 short sentences. Mark 2–4 key words with `**word**`; the panel highlights them.
- **Terms**: 2–3 beginner definitions, one sentence each, in the "Key words" box.
- **Points**: 2–4 facts with an icon. Each point starts with the part or number that matters, in bold.
- **Steps**: numbered, one action each, in build order. Name parts by reference (R1, Q1) and by value.
- **Warning**: copy safety text word for word from the build docs. Never shorten or rephrase it.
- **Callouts**: 3–5 cards. Title = reference and value. Text = one short line.
- **Specs**: `[item, value with unit, source]`. Source is `datasheet`, `listing`, `calculated: formula`, `estimate`, `decided`, or a doc section.

## Typical lesson order

1. Meet the system: all parts and how they connect.
2. One lesson per circuit block (power, drive, sense, MCU).
3. Build the board: full board, X-ray, solder order.
4. Harness and cables: colours, lengths, plugs.
5. On the machine: placement and cable routes.
6. Check and power up: continuity, one channel at a time.
7. Firmware: full config and the full simulation.

## Rules

- Numbers always have a unit. The UI says when a value is an estimate.
- No figurative language. Say the literal thing.
- Use the same name for a part everywhere: docs, hover label, callout, BOM.
- Copy facts from the docs. When the docs and the guide disagree, the docs win.
