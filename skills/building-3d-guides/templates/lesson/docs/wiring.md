# Two-channel LED dimmer: wiring

Example build for the guide template. Replace this file with the real build docs of your project.
The guide imports the tables below; tests fail when the 3D board and this file disagree.

## 1. Safety

Unplug the 12 V adapter before you solder or change a wire.

## 2. Board placement

Perfboard cut to 19 x 16 holes (48.3 x 40.6 mm). Holes are `column,row`, 1-based: column 1 at the left edge,
row 1 at the back edge. Parts on the top side, wires on the solder side.

| Ref | Part | Holes |
|---|---|---|
| J3 | 1x10 female header, MCU module | 2,2 3,2 4,2 5,2 6,2 7,2 8,2 9,2 10,2 11,2 |
| R1 | 470 Ω, channel 1 base | 3,5 3,9 |
| Q1 | 2N3904, flat face right, E at the front | 5,7 5,8 5,9 |
| R3 | 10 kΩ, channel 1 pulldown | 7,6 7,10 |
| J1 | XH 2P, LED strip 1 | 4,12 5,12 |
| R2 | 470 Ω, channel 2 base | 9,5 9,9 |
| Q2 | 2N3904, flat face right, E at the front | 11,7 11,8 11,9 |
| R4 | 10 kΩ, channel 2 pulldown | 13,6 13,10 |
| J2 | XH 2P, LED strip 2 | 10,12 11,12 |
| J4 | KF301 screw terminal, 12 V in | 16,3 18,3 |
| H1 | M2 standoff + screw, front left | 1,16 |
| H2 | M2 standoff + screw, front right | 19,16 |
| H3 | M2 standoff + screw, back, between J3 and J4 | 13,1 |

Rails on the solder side: GND on row 14, +12V on row 15, columns 2 to 18 (they stop one hole short of
the side edges, so the standoffs H1 and H2 clear them). Drill the three mounting holes to 2.2 mm.

## 3. Net table

Pin names: resistor pin 1 is the lead nearer the back edge. Transistor pins C, B, E.

| Net | Pins |
|---|---|
| GND | J3.1, J4.2, R3.2, R4.2, Q1.E, Q2.E |
| +12V | J4.1, J1.1, J2.1 |
| PWM1_MCU | J3.3, R1.1 |
| PWM1_BASE | R1.2, R3.1, Q1.B |
| LED1_K | Q1.C, J1.2 |
| PWM2_MCU | J3.4, R2.1 |
| PWM2_BASE | R2.2, R4.1, Q2.B |
| LED2_K | Q2.C, J2.2 |

## 4. Firmware

```cpp
// Generated from docs/pinmap.csv: one PWM pin per LED channel.
const uint8_t LED_PINS[] = {3, 4}; // channel 1 = GPIO3, channel 2 = GPIO4
const uint32_t PWM_FREQUENCY_HZ = 1000;
```

## 5. Build steps

1. Cut the perfboard to 19 x 16 holes.
2. Solder the low parts first: R1–R4.
3. Solder Q1 and Q2. Flat face to the right.
4. Solder J1, J2, J3 and J4.
5. Lay the GND and +12V rails on the solder side, then the signal wires.
6. Check continuity of every net in section 3 before power-up.
7. Screw the three M2 standoffs into H1, H2 and H3.
8. Plug the MCU module into J3.
