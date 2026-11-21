# Board layout and router

## Grid

- Holes on a 2.54 mm grid. The layout code uses 0-based `[column, row]`: column from the left edge, row from the back edge.
- The docs use the same grid, 1-based. The placement test adds 1.
- `hole(column, row, y)` in `boardModel.js` gives the local 3D point. The board top surface is at y = 0.

## Layout table entry

```js
{
  ref: 'R1', type: 'resistor', value: '470',
  pins: { a: [c + 1, r], b: [c + 1, r + 4] },        // holes
  nets: { a: 'PWM1_MCU', b: 'PWM1_BASE' },            // null = unused pin; it blocks every wire
  body: { column: [c + 0.51, c + 1.49], row: [r + 0.76, r + 3.24] }, // top-side outline in holes
}
```

- Per-channel parts use `c = first + width × (n − 1)`, so one formula serves the docs, the layout and the tests.
- Rails (buses) are fixed wires on chosen rows. The router taps them.
- The 3D model for each `type` is chosen in `partModel()` in `boardModel.js`. Turn the model so its pin 1 matches the layout.

## Common part sizes on the grid

| Part | Pins on the grid | Body (datasheet, typical) |
|---|---|---|
| Resistor DIN0207 1/4 W | 4 holes between leads (10.16 mm) | 6.3 × 2.5 mm |
| TO-92 transistor | legs bent to 2.54 mm, 3 holes in a line | 4.6 × 3.3 mm |
| Disc capacitor | 2 holes | 3.8 × 1.6 mm |
| JST XH header | 2.5 mm pitch; up to 4P fits the 2.54 mm grid | width (n − 1) × 2.5 + 4.9 mm, depth 5.75 mm |
| KF301 screw terminal | 5.0 mm pitch = 2 holes | 10 × 7.6 mm (2P) |
| Female header 1×n | n holes | 2.54 × n mm |

## Compact board rules

- Put all plugs of one load side by side, on one board edge.
- Channel width = the narrowest width that fits the plug housings of one channel plus the gap to the next.
- No empty rows: start the parts row right after the socket or rail rows.
- Ask the user whether the board may be cut. A cut board is the normal case.

## Router (`src/board/router.js`)

`routeBoard({ columns, rows, pads, buses, nets })` returns `{ wires, failures }`.

- `pads`: `[{ column, row, net }]`, all part pins. Pads with `net: null` block all wires.
- `buses`: `[{ net, points: [[column, row], …] }]`, straight rails.
- `nets`: `[{ net, pads: [[column, row], …] }]` in routing order.
- It works on a half-hole grid, so a wire can run along a hole row or between two rows.
- Dijkstra with costs: step 1, turn 4, crossing 6. Insulated wires may cross at right angles. They never share a run, never turn on another wire, and never touch a pad of another net.
- Route order: MCU signals first (longest), then local nets, then supply taps.
- `failures` must be empty; a test asserts it. If a net fails: move a part, widen the channel by one column, or change the order.

## Docs tables the tests read (`docs/wiring.md`)

```
## 2. Board placement
| Ref | Part | Holes |
|---|---|---|
| R1 | 470 Ω, channel 1 base | 3,5 3,9 |

## 3. Net table
| Net | Pins |
|---|---|
| PWM1_BASE | R1.2, R3.1, Q1.B |
```

Pin names in the net table: resistor pin 1 = the lead nearer the back edge; transistor C, B, E; connectors by number.
Keep the headings: the tests split the file on them.
