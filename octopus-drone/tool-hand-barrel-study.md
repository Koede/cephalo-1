# Tool hand v2: tools stored inside, center barrel — study and decision (2026-11-20)

Why: the built tool hand (`claude/tool-hand.md`) changes tools slowly (1.1–6.9 s; the single-turn cam passes every station). Forest asked for a better way, then: "some sort of selection under the hood, it should store them internally and extend them out one at a time to use".

## Faster-change options first offered (not chosen)
A endless cam (2.1–4.1 s), B bigger selector servo (355 g), C sliding cam lobe, D roll-to-pick with the lifter on the stator (about 1 s, about 300 g, no slip ring; was the recommendation), E one servo per finger (365 g). Superseded by the internal-storage request.

## Internal-storage options (figure `magazine_study.png`, script `magazine_study.py`; masses and times estimated)
| | Layout | Tool change | Motors | Slip ring | Mass | Reach load | Main risk |
|---|---|---|---|---|---|---|---|
| 0 | As built, fingers fold outside | 1.1–6.9 s | 2 | yes | 322 g (built) | 2.15 (desk test) | slow, tools exposed |
| **1** | **Revolver: tools in a magazine inside, one fed into a front spindle** | **about 1 s** | **spin + index + push** | **no** | **335 g** | **2.13** | **feed must seat and pull cleanly** |
| 2 | Carousel, each tool on its own spindle | about 1 s | 3 | no | 375 g | 2.26 | heavy, tool off axis |
| 3 | Linear cassette | 0.5–1.5 s | 3 | no | 330 g | 2.11 | 96 mm wide body |
| 4 | Pen click, angled rods | about 0.5 s | 2 | no | 285 g | 1.98 | thin tools only |
| 5 | Flip-out shell | 1–3 s | 2 | yes | 345 g | 2.17 | wide when a tool is out |

## Decision: 1, modified by Forest
- "it will have a cam that will angle it so it extends from the center specifically"
- "there will be a center barrel essentially that will rack in the right tool and retract it back into its correct slot"

So: five slots around the axis inside the body; a center barrel on the axis; a cam steers the selected tool from its slot into the barrel as it is fed forward; it works standing out of the barrel front, on the centre; it is drawn back into its own slot. The barrel carries the drive; no slip ring. Tools: Wera 893 bit holder, Wera 870/1 square drive + socket, pin chuck, magnet + hook, and a spare bit holder.

Left to the build to settle with numbers: whether the magazine turns to a fixed feed station or the barrel's loading port turns to the slot (which could let the spin servo do the selecting and remove one actuator); cam form; feed actuator. Target ≤ 335 g, cap 350 g. CAD build started 2026-11-20 in `/home/claude/barrelhand`; results go in a separate doc.
