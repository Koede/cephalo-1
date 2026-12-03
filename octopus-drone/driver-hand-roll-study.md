# Finger driver hand: rotating as a whole — study and decision (2026-11-20)

Ask (Forest, after the finger driver hand, `claude/driver-hand-fingers.md`): "Can the hand rotate" → "reduce redundant mechanisms, make it able to rotate as a whole". As built only the bit socket spins; the coupler is the fixed bayonet and all eight arm joints are pitch or yaw, so the hand cannot roll about its own axis.

Figure `roll_study.png` (script `roll_study.py`; sent in the chat). Masses are estimates. Reach load = (1.82 + m g (0.441 + c)) / 1.63.

| | Option | Whole hand rotates | Bit drive | Fingers hold the screw while it turns | Rotation mechanisms | Motors | Mass | Reach load | Main risk |
|---|---|---|---|---|---|---|---|---|---|
| 1 | Keep as built | no | endless | no | 1 | 4 | 280 g (built) | 1.94 | cannot line a finger up with the work |
| 2 | Wrist-roll servo behind the hand | ±150° est. | endless | no | 2 | 5 | 355 g | 2.22 | heaviest, longest, redundant |
| **3** | **Whole hand is the spindle, slip ring** | **endless** | **endless, hand spins with the bit** | **yes; fingers also a chuck** | **1** | **4** | **295 g** | **1.99** | **servo bus data through a slip ring; open hand sweeps 168 mm** |
| 4 | Whole hand is the spindle, cable loop | ±540° | ratchet holder, no drilling | yes | 1 | 4 | 285 g | 1.96 | slow driving |
| 5 | One motor + lock (bit-only or whole hand) | ±180° est. | endless | only in whole-hand mode | 1 + lock | 5 | 300 g | 2.00 | most parts |

**Decision: 3** (recommended and chosen). Dropped: separate printed spindle, its two bearings, grub-screw joint. Added: Adafruit 775 slip ring (SRC012C-6, 6 wires, 2 A each, 300 rpm, adafruit.com), thin-section bearing pair, gear pair (the slip ring sits on the axis, so the spindle servo moves off axis). 6 V regulator moves to the rotor.

CAD build started 2026-11-20 in `/home/claude/spinhand`; results go in a separate doc.
