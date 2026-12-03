# Tool hand (multi-tool fingers) — study and decision (2026-11-20)

Ask (Forest): a new hand that is "a bunch of fingers, but at the tip of them are different tools"; the fingers are not like human fingers but attach all the way at the wrist and "just bend down and get out of the way for the other tools to work". Tools named: a screwdriver, Phillips or with detachable heads; a socket wrench with an empty slot that sockets go into; "a few other tools"; about 4 fingers.

Figure `toolhand_study.png` (script `toolhand_study.py`; sent in the chat). Masses are estimates. Reach load = (1.82 + m g (0.441 + c)) / 1.63.

| | Layout | Tool change | Rotary drive | Motors | Slip ring | Mass | Reach load | Main risk |
|---|---|---|---|---|---|---|---|---|
| 0 | No new hand: spinning finger hand + tool rack on the stand | at the rack, ~10 s | whole hand spins | 4 | yes | 295 g | 1.99 | rack alignment; not what was asked |
| 1 | Four servo tool fingers on a spinning wrist | ~1 s | whole hand spins | 1 + 4 | yes | 365 g | 2.21 | heaviest |
| **2** | **Four tool fingers, one selector cam, spinning wrist** | **~1 s** | **whole hand spins** | **1 + 1** | **yes** | **325 g** | **2.08** | **cam and latch are new parts** |
| 3 | Tool fingers indexed by the spin motor + a brake | 2–4 s | whole hand spins | 1 + 1 | no | 310 g | 2.03 | most intricate |
| 4 | Still wrist, raised tool docks onto a centre spindle | ~1 s | spindle docks | 1 + 4 | no | 360 g | 2.19 | 8 small fingertip bearings |
| 5 | Tilted turret (microscope nosepiece) | ~1 s | spindle docks | 1 + 1 | no | 300 g | 2.00 | not fingers; bulky near the work |

**Decision: 2** (recommended and chosen).

**Tools chosen:** screwdriver bit holder and 1/4 in square socket drive (given), plus all four offered extras: pin chuck for small drills, magnetic pick-up / poker, pen / scribe holder, hook and pry tip. Fitted on four fingers as: (1) Wera 893/4/1 K magnetic bit holder; (2) 1/4 in hex → 1/4 in square drive adapter with ball detent; (3) hex-shank pin chuck (drills, burrs, and it holds a scriber point or pen refill); (4) magnet poker combined with a hook/pry tip. Every fingertip is the same 1/4 in hex receiver so tools can be swapped by hand.

Build brief: hand base of coupler rev B unchanged; rotor on thin-section bearings, endless rotation; Adafruit 775 slip ring on the axis; spin servo off axis through a 1:1 gear pair; one selector servo on the rotor turning a five-station cam (tool 1–4 up, all folded); raised finger held positively (not by servo torque) against 8 N push, 8 N side load and the spin torque; folded fingers swing back ≥ 150° and lie along the stator and arm tip. Target ≤ 325 g, cap 340 g. CAD build started 2026-11-20 in `/home/claude/toolhand`; results go in a separate doc.

Note: the build of the spinning finger hand (`claude/driver-hand-roll-study.md`, option 3) was stopped by Forest before it finished; it has no CAD. The spinning wrist is designed inside this hand instead.
