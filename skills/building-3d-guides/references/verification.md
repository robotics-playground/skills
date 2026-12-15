# Verification

## Tests (vitest, `npm test`)

| Test | Proves |
|---|---|
| CSV parser | Quotes, commas, byte order mark, empty fields |
| BOM line totals equal the TOTAL row; each line = qty × unit cost | Docs are consistent; catches a CSV row with an unquoted comma |
| Pin map has the expected channels | Pin map is complete |
| Pin nets equal the docs net table | Board netlist matches the wiring doc |
| Parts equal the docs placement table | Doc holes and 3D holes are the same |
| Every pin in its own hole inside the board | No shared hole, nothing off the board |
| No two part bodies overlap | Parts fit physically |
| Every net routed, also the partial boards | Router succeeded |
| All pads of a net connected; no wire on another net's pad; no crossing on a pad | Wires are real and safe |
| Simulation model values | Formulas and constants (with sources) |
| Generated config equals the docs block | Firmware text cannot drift from the pin map |

## Each check must be able to fail

Break it once, run the tests, see red, undo the change.

| Test | Mutation that must turn it red |
|---|---|
| Pin nets equal the docs net table | Swap two transistor pins in `layout.js` |
| Parts equal the placement table | Change one hole in `docs/wiring.md` |
| No body overlap | Move one resistor into its neighbour |
| Router never touches other-net pads | Let the router pass any pad |
| Generated config equals the docs block | Change one pin in `docs/pinmap.csv` |
| BOM total | Change one line total |

## In the browser (Chrome)

- `npm run dev`. Open every lesson by its hash route and take a screenshot of each.
- Callout leaders end on the correct parts.
- X-ray and Flip on the board lessons; orbit under the board.
- Try panel: Run, every slider, every fault button. The 3D parts react.
- Machine lesson: the model loads (or the placeholder shows); every placement is on the correct face.
- Console: no errors.
- 390 px width: no horizontal scroll.
- Time the loader in a focused tab.

## Code check before the report

Look for duplicated code, long functions, long parameter lists, dead code and options nobody asked for. Fix what this work created. Name older problems without fixing them.

## Report

State what was verified and how (tests, screenshots). List the estimates the user must measure on the real parts. List open conflicts with numbers.

## Shell tests (world and tour)

| Shell | Test | Proves |
|---|---|---|
| world | Same seed gives the same state after N steps | The simulation is deterministic |
| world | No two robots in one cell; battery ≥ 0; every job ends | Simulation rules hold |
| world | KPI values equal a recomputation from the state | Panels and 3D read one state |
| tour | FK of IK returns the target within 0.5 mm; unreachable targets are rejected | Kinematics are right |
| tour | Trajectory stays under max speed and acceleration and ends on the target | Motion is physical |
| tour | Demo routine finishes; URL state round-trip; spec table equals `product.js` | Behaviour and data match |

Run all: `cd templates/<core|lesson|world|tour> && npm test`. A change to core must keep every shell green.
