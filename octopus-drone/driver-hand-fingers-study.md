# Driver hand: making it work as fingers too — study and decision (2026-11-20)

Ask (Forest, after seeing the built iris chuck, `claude/driver-hand-iris.md`): "I want it to function as fingers too". The iris hand only pinches: 10 mm stub tips, 6.1–54.7 mm, holds while spinning only 6.1–7.5 mm.

Figure `finger_study.png` (script `finger_study.py`; sent in the chat). Masses and forces are estimates unless marked built. Reach load = root joint ÷ rated in the flat reach, (1.82 + m g (0.441 + c)) / 1.63.

| | Option | Opening | Holds while spinning | Wraps | Fingers one by one | Bit torque limit | Motors | Mass | Reach load | Main risk |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | Keep iris chuck as built | 6.1–54.7 mm | only 6.1–7.5 mm | no | no | 0.74 N·m | spindle + pawl | 294 g (built) | 1.96 | – |
| 2 | Long fingertips (+25 mm, pads) on the iris jaws | same | same | no | no | 0.74 | same | 303 g | 1.99 | side load on jaw pivots; fingers hide a 50 mm bit |
| 3 | Iris jaws with a sprung second link | same | same | partly | no | 0.74 | same | 312 g | 2.02 | small sprung hinges in resin |
| 4 | Screw-ring claw + steel bit socket (recommended) | 0–125 mm | any size (thread self-locks) | partly | no | spindle 1.96, arm 1 | same | 284 g | 1.94 | printed thread wear, new linkage |
| **5** | **Three separate servo fingers around a spinning socket** | **0–110 mm** | **fingers do not spin** | **yes** | **yes** | **spindle 1.96, arm 1** | **spindle + 3 finger servos** | **272 g** | **1.90** | **weak grip with SC09: 1.4 N rated / 4.5 N stall per fingertip** |

**Decision: 5** (Forest chose it over the recommended 4). Consistent with the earlier hand3 preference for independently moving fingers.

Build brief: frame does not spin; ST3215-HS spindle turns a bought steel 1/4 in magnetic bit holder in bearings; three two-phalanx fingers, one servo each, second phalanx underactuated so it wraps; fingertips meet on the axis; fingers fold clear of the bit for driving; hand base of coupler rev B unchanged; cap 300 g; a stronger finger servo than SC09 to be looked for (target ≥ 5 N continuous per fingertip). The iris ring, jaws and pawl are dropped. CAD build started 2026-11-20; results go in a separate doc.
