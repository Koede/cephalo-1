# Hand exo option study: SCORE stage

Script: `calc/score/score.py`. Output: `calc/score/out.txt`. Inputs are the rough figures in `calc/C1..C8/out.txt`; their tags carry over. Rules come from `seed.md` section 3.

## 1. Scoring rule

- Each criterion is scored 0-10 with the seed rule, using linear interpolation between the listed points:
  - **K1**: T_usable 0.05→3, 0.10→5, 0.20→8, ≥0.30→10. Then −2 if rpm at 0.1 N·m is below 100, −1 if it is above 300, −2 if tip deflection is over 1.0 mm, −1 if it is 0.5-1.0 mm. Floor 0.
  - **K2**: 10 × passes / 8.
  - **K3**: 10 × points / 12.
  - **K4**: mean of four sub-scores: m_f, m_t, p_c, and don/doff time minus 1 per blocked task.
  - **K5**: 10 − deductions − floor((h − 20)/20).
  - **K6**: mean of swap time, seat strength and 2 × number of module types.
  - **K7**: USD at the listed breakpoints.
- Total = Σ(weight × score)/10. Weights are K1 22, K2 20, K3 18, K4 15, K5 12, K6 8, K7 5 (max 100).
- **Ranking basis: the AS-FIXED total.** Every concept gets the same set of cheap design-rule fixes, and each fix pays its mass, time, cost and risk penalty:
  - LiPo moved to a wrist pod: +6 g, +3 s, +$3 (guess).
  - Snap petals given TPU edges or a damper.
  - Lace motor given a hardware current limit (ILIMIT); show flaps made to open outward only.
  - C4: mechanical fist retract, +5 g, +$3 (guess), and −1 K5 for the extra bench test.
  - C7: driver module holstered on the forearm, +5 g, +3 s, +$2 (guess). This costs C7 its aim point.
  - Fixes that are inherent to a concept stay failed. C6 check 4 is the arm out past the fist.
  The as-specified total is shown next to it, together with the "must fix before build" flags.
- **Tie rule:** totals within 1.0 point count as a tie. Ties are broken first by how often the concept is in the top 3 across the sensitivity cases, then by the push-path physics case.

## 2. Consistency check and corrections

All agents used the same core assumptions; I re-derived each of these:
- Plate anchor T_anchor = (8 − 2 kPa) × 800 mm² × 50 mm = 0.24 N·m (calc), in C2, C4, C5, C6 and C8.
- The 8 kPa continuous limit, because every drive lasts more than 5 s.
- Lateral load 3 N = 10 % of the 30 N push (guess).
- PETG E = 2.0 GPa.
- The C2 tissue-compliance model (0.4 mm at 5 kPa, guess), reused by C3-C6 and C8.
- 1 A DRV8830 cap on the 298:1 motor: 0.234 N·m at 74 rpm at 0.1 N·m (calc).
- The hours-to-K5 floor rule.

The interpolations reproduce the agents' sub-scores. I made these corrections (CORR):

| # | Where | What was inconsistent | Correction | Effect |
|---|---|---|---|---|
| 1 | K4 blocked tasks, all | Each agent counted differently. C1 counted typing as blocked by its closed thimble; C2, C3 and C8 did not, though their fingertip cups also cover the pulp. C6 counted pinch and writing as one task. | One rule for everyone. Fist and writing are blocked if a rigid part spans the PIP. Pen pinch and writing are blocked if the pulp is covered or a thumb-web strap is in the way. Typing is blocked if the pulp is covered. Counts: C1 4, C2 3→4, C3 3→4, C4 1→2, C5 1→2, C6 1→2, C7 2→3, C8 3→4 | K4 −0.25 for each extra task |
| 2 | C5 K3 wrap | Scored 2, but the jamming sleeve stiffens and does not "close visibly by itself". The C5 agent said so itself. | 2→1, so 11→10 points | K3 9.17→8.33 |
| 3 | C5 K6 types | The gripper was credited through the rotary hex coupling. C2 and C3 have the same through-module spline and were not credited. | Gripper dropped: 5→4 types | K6 9.67→9.00 |
| 4 | C6 K6 swap | 4 s for the same dovetail A seat that iface.md gives as ~3 s (guess). C2's extra second is its tendon hook, which C6 does not have. | 3 s | K6 8.67→9.00 |
| 5 | C6 K5 | C1 lost 1 point for the 3 mm D-shaft to H4 holder coupling. C6's arm-tip pod uses the same Pololu motor and H4 bit and was not charged. | −1 more | K5 4→3 |
| 6 | C7 K1 | The drawn mode used 1.5 N lateral load where everyone else used 3 N. | At 3 N the tip deflection is ~0.1 mm (calc) | No score change |
| 7 | C5 K4 | The as-specified K4 used the fixed 212 g. | As-specified uses 205.7 g; fixed uses 212 g | K4 6.41→6.20 as-specified |
| 8 | Totals, all | Agents mixed "as specified" and "with fixes" totals, each with their own fix set and no fix penalties (C2 67.8, C4 67.3, C5 69.2, C6 69.9, C7 72.4, C8 67.1). | One uniform fix set with penalties (section 1) | See table |
| - | C3 K3 holster | Considered and **rejected**: the left hand can still swap with one hand, the same case as C1. | Kept at 2 | - |
| - | Not scored by K1 (physics gap) | The 30 N push path: C1 ring 20 kPa; C4 bracer 14 kPa for 7.8 s; C6 web loops 31/19 kPa (all calc). Each is over its skin limit, yet K1 only scores twist. | Added as the "push-path gate" sensitivity case, not to the base score | See section 4 |

## 3. Score table

Each cell gives the raw figure → score. The K2 tag gives the failed checks; [ ] gives the value after the fixes.

| Concept | K1 (22) T_usable N·m / rpm@0.1 / defl mm | K2 (20) passes/8 | K3 (18) pts/12 | K4 (15) m_f g / m_t g / p_c kPa / don s − blocked | K5 (12) deductions + h | K6 (8) swap s / seat / types | K7 (5) USD | **Total spec** | **Total fixed** |
|---|---|---|---|---|---|---|---|---|---|
| C1 Ring Driver | 0.050 / n.r. / 0.87 → **0.0** | 7 (fails 8) → 8.75 [10] | 7 → 5.83 | 46.4 / 82.5 / 6.9 / 16 − 4 → 6.76 | 4 + 50 h → 5 | 3 / pass / 4 → 9.00 | 136 → 4.60 | 53.6 | **56.1** |
| C2 Pointer Half-Gauntlet | 0.234 / 74 / 1.07 → **4.68** | 7 (fails 5, MUST FIX) → 8.75 [10] | 11 → 9.17 | 46.1 / 118 [124] / 5.0 / 20 [23] − 4 → 6.55 [6.34] | 5 + 87 h → 2 | 4 / pass / 4 → 8.67 | 187 [190] → 3.01 [2.93] | 65.0 | **67.1** |
| C3 Mark Gauntlet | 0.234 / 74 / 0.87 → **5.68** | 6 (fails 2, 8) → 7.50 [10] | 11 → 9.17 | 55.8 / 272.5 / 7.7 / 37 − 4 → 3.73 | 7 + 191 h → 0 | 5 / pass / 4 → 8.33 | 297 → 0.08 | 56.3 | **61.3** |
| C4 Hidden Blade | 0.20 / 153 / 2.54 → **6.00** | 6 (fails 4, 8) → 7.50 [10] | 10 → 8.33 | 4.5 / 170.5 [175.5] / 5.0 / 30 − 2 → 7.41 [7.37] | 5 [6] + 100 h → 1 [0] | 5 / pass / 4 → 8.33 | 204 [207] → 2.56 [2.48] | 63.5 | **67.2** |
| C5 Knuckle Bevel | 0.20 / 171 / 1.05 → **6.00** | 7 (fails 5, MUST FIX) → 8.75 [10] | 10 (CORR) → 8.33 | 51.2 / 205.7 [212] / 5.0 / 18 [21] − 2 → 6.20 [6.01] | 6 + 158 h → 0 | 3 / pass / 4 (CORR) → 9.00 | 251 [254] → 1.31 [1.23] | 62.9 | **65.0** |
| C6 Switchblade Sixth Digit | 0.234 / 74 / 0.92 → **5.68** | 5 (fails 4, 5, 8, MUST FIX) → 6.25 [7 → 8.75] | 9 → 7.50 | 0 / 122 [128] / 5.0 / 15 [18] − 2 → 8.61 [8.40] | 4 (CORR) + 88 h → 3 | 3 (CORR) / pass / 4 → 9.00 | 189 [192] → 2.96 [2.88] | 63.7 | **68.3** |
| C7 Dock and Draw | 0.20 held / 170 / 0.05 → **8.00** | 5 (fails 4, 5, 8, MUST FIX) → 6.25 [10] | 8 [7] → 6.67 [5.83] | 13.1 / 154.5 [159.5] / 4.7 / 19 [22] − 3 → 7.89 [7.70] | 5 + 66 h → 3 | 1 / pull fails → 5 / 4 → 7.67 | 132 [134] → 4.77 [4.69] | 66.0 | **71.7** |
| C8 Zero-Power (baseline) | 0.24 / 15 (scored as 0) / 1.17 → **4.80** | 7 (fails 8) → 8.75 [10] | 7 → 5.83 | 46.9 / 80.2 [81.2] / 5.0 / 20 − 4 → 6.93 [6.92] | 5 + 59 h → 4 | 3 / pass / 4 → 9.00 | 92 → 6.49 | 64.2 | **66.7** |

All totals are (calc). Tags on the raw values:
- Torque, rpm and deflection: (calc), from guessed tissue stiffness and lash.
- Motor and driver specs: (looked up: pololu.com/product/994, mi.com Xiaomi specs).
- Masses: mostly (guess) part masses summed (calc). The GM2804 and Xiaomi masses are (looked up).
- Don/doff times and build hours: (guess).
- Prices: partly (looked up: pololu.com, robotshop, adafruit, ebay), the rest (guess).

## 4. Sensitivity

All cases use the as-fixed variants. Changing one weight rescales the others so the weights still sum to 100.

| Case | 1st | 2nd | 3rd | 4th | 5th |
|---|---|---|---|---|---|
| Base | C7 71.7 | C6 68.3 | C4 67.2 | C2 67.1 | C8 66.7 |
| K1 weight ×1.3 (28.6) | C7 72.4 | C6 67.4 | C4 66.6 | C2 65.4 | C8 65.1 |
| K1 weight ×0.7 (15.4) | C7 71.0 | C6 69.3 | C2 68.8 | C8 68.3 | C4 67.8 |
| Tissue compliance ×0.7 (most uncertain figure; it moves the deflection penalties) | C7 71.7 | C2 69.3 | C6 68.3 | C5 67.2 | C4 67.2 |
| Tissue compliance ×1.3 | C7 71.7 | C4 67.2 | C2 67.1 | C8 66.7 | C6 66.1 |
| Build hours ×0.7 (all guesses) | C7 72.9 | C4 69.6 | C6 69.5 | C2 68.3 | C8 66.7 |
| Build hours ×1.3 | C7 70.5 | C4 67.2 | C6 67.1 | C2 65.9 | C8 65.5 |
| Push-path gate: −2 K1 if the 30 N push exceeds its skin limit | C7 71.7 | C2 67.1 | C8 66.7 | C5 65.0 | C6 63.9 |
| K3 weight ×1.3 (23.4) | C7 70.8 | C6 68.8 | C2 68.7 | C4 68.2 | C5 66.2 |
| C7 K1 scored in finger-aimed (docked) mode only = 5.0 | C6 68.3 | C4 67.2 | C2 67.1 | C8 66.7 | C7 65.1 |

- **Does the winner change?** Not under ±30 % on the top weight (K1), on tissue compliance, or on build hours. C7 wins every one of those cases, by 1.4-5.0 points. It loses first place only in the last case: when K1 counts only screwdriving with the finger-aimed bit, which is Forest's literal "extend my finger and screwdrive". C7 really drives screws only when the module is drawn and held in the palm.
- Places 2-5 (C6, C4, C2, C8) sit within ~1.6 points of each other (calc), and swap order in most cases.
- Top-3 count over the 10 cases: C7 9, C6 8, C4 6, C2 6, C8 1.
- **The rubric barely separates the powered concepts from the zero-power baseline.** C8 scores 66.7, 0.4-0.5 below C2 and C4 (calc). K3's "tech" points and C8's 15 rpm are what separate them, and K1's rpm step is −2 at both 15 and 74 rpm.

## 5. Top three

C4 and C2 tie for third (67.2 vs 67.1). The tie rule picks **C2**:
- Their top-3 counts are equal (6 each).
- In the push-path physics case C2 holds 67.1 and C4 falls to 62.8.
- C4 also brings a fist spike, a 97 mJ spring launch, and hex tube that may not be orderable.

1. **C7 Dock and Draw: 71.7 fixed, 66.0 as specified.**
   - Strengths: best real driving, 0.20 N·m at 170 rpm with 0.05-0.1 mm wobble (held); cheapest powered concept; light finger at 13 g.
   - Caveat: it **changes the goal**. Full torque needs the module held in the palm, so "extend my finger and screwdrive" survives only as a light 0.05 N·m docked mode.
   - The forearm-holster fix (which clears checks 4 and 5) removes even that docked mode.
   - The magnetic dock fails the 45 N pull case on purpose.
2. **C6 Switchblade Sixth Digit: 68.3 fixed, 63.7 as specified.**
   - Strengths: best wearability (bare finger), big wow.
   - Its 30 N push path is unsolved at 31 kPa (calc). The likely fix is a wrist cuff with a hinged link (+25 g, guess).
   - Check 4 (a rigid 120 mm arm stays out past the fist when the battery is dead) is built into the concept and fails even after fixes.
3. **C2 Pointer Half-Gauntlet: 67.1 fixed, 65.0 as specified.**
   - Strengths: best match to Forest's words (11/12); the push goes into the fingertip wall at 200 kPa, right at the limit.
   - Weaknesses: 74 rpm, 1.07 mm wobble, K5 = 2 (4 unproven mechanisms, ~87 h).
   - MUST FIX: the cell sits on the plate; move it to a wrist pod.

Close behind: C4 (67.2), C8 (66.7, baseline) and C5 (65.0). C3 (61.3) and C1 (56.1) are out. C1 scores K1 = 0 because it cannot reach 0.1 N·m.

**Recommended for the attack stage:** a hybrid of C7 and C2 is worth testing. It would pair C2's finger-tendon extend and plate anchor with C7's drawable Xiaomi-core module for full-torque work. Together they could cover both the literal wish and real torque.
