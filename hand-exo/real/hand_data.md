# Real hand dataset for the parametric hand model (R1)

Files: `hand_data.json` (all numbers, per-variable tags, sources), `build_hand_data.py` (makes the json), `ansur_stats.py` (percentiles and correlations from the ANSUR II CSVs; **not run**, see Status). Frame: mm, x along the index finger from the MCP flexion axis, y toward the thumb, z up, right hand. Tags: **L** looked up, **C** calc, **G** guess. In the table, **D** after the tag means derived by proportion or geometry; no D means it is a survey measurand.

## Status: read this first

- **The ANSUR II CSVs could not be downloaded.** `tools.openlab.psu.edu`, `apps.dtic.mil` (Gordon 2014, Greiner 1991) and zenodo were refused by the session network. So no percentile, correlation or regression below was computed from raw data (the script is written and tested on synthetic data only).
- **What is verified (L, from web-search summaries, pages not opened):** hand length and breadth 5/50/95 for both sexes (S1), the ANSUR II combined means of palm length and wrist/hand circumference (S2), index finger length means and SDs (S3), the DIP/PIP slope 0.69 (S11), finger-pad modulus (S10), cuff pressure bands (S8), finger/palm discomfort thresholds (S9).
- **Everything else is G**: recalled from Garrett/Buchholz/ANSUR I style tables or estimated, not checked. That covers all joint breadths and depths, bone fractions, skin-to-joint depths, arch, CMC and web positions, soft-tissue thickness and every correlation. Treat G values as plausible to about 10 to 15 %, not as measurements.
- The numbers that matter most for the CAD (finger reach, wrist-crease position, joint widths) should be replaced by Forest's own measurements; see Sizing.

## How p5/p50/p95 are built

Hand length (HL) and hand breadth (HB) are the published percentiles (S1). Every other length is its p50 x HL_p/HL_50, and every breadth, depth and circumference is its p50 x HB_p/HB_50. So the p5 column is one consistent small hand and the p95 column one large hand (calc). It is not the marginal 5th percentile of each variable, which is closer to the median because r with hand length is below 1. HL here is the ANSUR II length (stylion to middle fingertip); sources disagree on whether the wrist crease or the stylion is the start, a difference of a few mm (S1 vs S2 text).

## Table (mm; p5/p50/p95)

| variable | male | female | tag |
|---|---|---|---|
| hand_length | 177/193/210 | 165/180/199 | L |
| hand_breadth_metacarpale | 81/88/96 | 72/78/85 | L |
| palm_length | 106.5/116.1/126.3 | 99.3/108.3/119.7 | C |
| hand_circumference_metacarpale | 195.1/212/231.3 | 172.6/187/203.8 | G |
| wrist_circumference | 161.1/175/190.9 | 143.1/155/168.9 | G |
| wrist_breadth_bistyloid | 55.2/60/65.5 | 48/52/56.7 | G |
| wrist_depth_dorsopalmar | 40.5/44/48 | 35.1/38/41.4 | G D |
| index_finger_length_crease_to_tip | 67.7/73.8/80.3 | 62.1/67.8/75 | L |
| middle_finger_length_crease_to_tip | 74.5/81.2/88.4 | 68.4/74.6/82.5 | G D |
| index_metacarpal_bone_length | 62.8/68.5/74.5 | 58.6/63.9/70.6 | G D |
| index_proximal_phalanx_bone | 36.3/39.6/43.1 | 33.4/36.4/40.2 | G D |
| index_middle_phalanx_bone | 20.9/22.8/24.8 | 19.2/21/23.2 | G D |
| index_distal_phalanx_bone | 15.6/17/18.5 | 14.3/15.6/17.2 | G D |
| index_pulp_beyond_bone_tip | 4/4.4/4.8 | 3.8/4.1/4.5 | C D |
| index_base_crease_past_mcp_axis | 9.2/10/10.9 | 8.5/9.3/10.3 | G D |
| index_tip_x_from_mcp_axis | 76.9/83.8/91.2 | 70.7/77.1/85.2 | C D |
| index_proximal_skin_len | 29/31.6/34.4 | 26.6/29/32.1 | C D |
| index_middle_skin_len | 20.9/22.8/24.8 | 19.2/21/23.2 | C D |
| index_distal_skin_len | 17.8/19.4/21.1 | 16.4/17.9/19.8 | C D |
| index_breadth_dip | 15.5/16.8/18.3 | 13.8/14.9/16.2 | G |
| index_depth_dip | 11.5/12.5/13.6 | 10.3/11.2/12.2 | G |
| index_breadth_pip | 17.9/19.5/21.3 | 15.9/17.2/18.7 | G |
| index_depth_pip | 14.7/16/17.5 | 13.3/14.4/15.7 | G |
| index_breadth_mcp | 19.8/21.5/23.5 | 17.5/19/20.7 | G |
| index_depth_mcp_dorsal_to_palm | 24.4/26.5/28.9 | 21.7/23.5/25.6 | C D |
| index_breadth_midphalanx | 14.7/16/17.5 | 13.1/14.2/15.5 | G |
| index_depth_midphalanx | 12.4/13.5/14.7 | 11.3/12.2/13.3 | G |
| fingertip_breadth | 13.8/15/16.4 | 12.4/13.4/14.6 | G |
| fingertip_depth | 9.7/10.5/11.5 | 8.8/9.5/10.4 | G |
| middle_finger_breadth_pip | 18.5/20.1/21.9 | 16.3/17.7/19.3 | G |
| thumb_breadth_ip | 19.9/21.6/23.6 | 18/19.5/21.2 | G |
| thumb_length_tip_to_web | 56.7/61.8/67.2 | 52.8/57.6/63.7 | G |
| mcp_axis_to_dorsal_knuckle_skin | 8.7/9.5/10.4 | 7.8/8.5/9.3 | G D |
| mcp_axis_to_palm_skin | 15.6/17/18.5 | 13.8/15/16.3 | G D |
| dorsal_skin_to_joint_centre_mcp | 8.7/9.5/10.4 | 7.8/8.5/9.3 | G D |
| dorsal_skin_to_joint_centre_pip | 7.4/8/8.7 | 6.6/7.2/7.8 | G D |
| dorsal_skin_to_joint_centre_dip | 5.7/6.2/6.8 | 5.2/5.6/6.1 | G D |
| mcp_centre_spacing_index_to_middle | 20.9/22.7/24.8 | 18.7/20.3/22.1 | C D |
| index_middle_gap_at_rest_prox_phalanx | 0/2/4 | -0.5/1.5/3.5 | G D |
| arch_index_vs_middle_mc_head_dz | 0.3/1.5/2.7 | 0.3/1.5/2.7 | G D |
| arch_ulnar_mc5_head_dz | 7.5/10/12.5 | 6.5/9/11.5 | G D |
| wrist_crease_x_from_mcp_axis | -97.3/-106.1/-115.4 | -90.8/-99/-109.5 | C D |
| thumb_cmc_x | -69.8/-76.1/-82.8 | -63.2/-69/-76.3 | G D |
| thumb_cmc_y_toward_thumb | 23/25/27.3 | 20.3/22/24 | G D |
| thumb_cmc_z | -10/-8/-6 | -9/-7/-5 | G D |
| web_crotch_x | -21.1/-23/-25 | -19.7/-21.5/-23.8 | G D |
| thumb_index_tip_span_max | 141.6/154.4/168 | 132/144/159.2 | G |

## Finger model (male p50, HL 193)

Joint-centre to joint-centre bones: proximal 39.6, middle 22.8, distal 17.0 mm (G; fractions of HL 0.205, 0.118, 0.088; metacarpal 0.355). Skin tip lies 4.4 mm past the bone tip (C). Palmar crease to crease: 31.6 / 22.8 / 19.4 mm, sum 73.8 = S3 (C). Female factor 0.987 on the finger bones (C). **Fingertip at x = 83.8 (male p50), 77.1 (female p50), 91.2 (male p95), 70.7 (female p5).** The first CAD used 94, which is beyond the male p95 (C vs the old guess); its phalanges 45/25/24 are longer than the p50 here (39.6/22.8/17).
Wrist crease at x = -106 (male p50), -99 (female p50) (C from palm length; old CAD -110). Index and middle MCP centres are 22.7 mm apart (C), so the gap between the two fingers at rest is about 2 mm (G, 0 to 6): a splint wall between them does not fit without spreading the middle finger.

## Joint motion, soft tissue, pad, pressure

| item | value | tag |
|---|---|---|
| Index MCP flexion, active | mean 86 (SD 9), design 0 to 90 deg; active extension 0 to 20; abduction -15 to +20 | L S12 mean, G ranges |
| Index PIP flexion | mean 97 (SD 17), design 0 to 100 | L S12 / G |
| Index DIP flexion | mean 82 (SD 14), design 0 to 80, extension 0 to 5 | L S12 / G |
| DIP vs PIP coupling | slope 0.69 (SD 0.36), r 0.98, cadaver; use DIP = 0.67 PIP (the 2/3 rule, recalled) | L S11 / G |
| Dorsal hand skin + fat | skin 1.2, fat 2.2, total 3.4 (range 2 to 5.5) | G; skin 0.5 to 4 mm in general, forearm skin 1.7 (L S13) |
| Finger dorsum over phalanx / over joint | 2.5 / 2.0 | G |
| Palm skin + fat; finger pulp (distal pad) | 5.0; 6.0 (range 4.5 to 8) | G |
| Fingertip pad modulus | 28 kPa (27.7 to 28.6); ridge layer 108 to 134 kPa | L S10 |
| Pad stiffness, small load | 0.7 N/mm = 28 kPa x 150 mm2 / 6 mm; stiffens with load | C |
| Cuff (circumferential) pressure | discomfort 16 to 34, pain 20 to 27, unbearable under 40 kPa | L S8 |
| Local discomfort threshold | finger 188 kPa, palm 200 kPa (arthritis pilot, secondary quote, small contact) | L S9 |
| Nail-bed pain threshold | 615 kPa (carried over from the earlier study, not re-verified) | L S14 |
| Dorsal-hand pressure pain threshold | **not found**; no number given. Keep the 8 kPa continuous / 16 kPa for 5 s design limits (project targets, not thresholds) | G |
| Capillary closing | about 4.3 kPa (32 mmHg), recalled | G |

The 188 to 200 kPa local values and the 16 to 34 kPa cuff values are different things (a small pad vs a ring around a limb). A plate with straps is closer to the cuff case, which is why the 8 kPa target stays.

## Correlations with hand length (within sex)

All **G** (typical ANSUR-style magnitudes; replace with the script output): palm length 0.85, middle finger length 0.85, index finger length 0.82, index metacarpal 0.80, proximal phalanx 0.78, middle 0.72, distal 0.62, thumb length 0.70, hand breadth 0.55, hand circumference 0.60, wrist circumference 0.50, finger breadths 0.40 to 0.45, finger depths 0.30 to 0.35, skin thickness about 0.1. The one verified statement (S4, Buchholz 1992): hand-length regressions explain 49 to 99 % of kinematic segment length.

## Recommended default and sizing rule

- **Default model for an unknown adult male: male p50** (HL 193, HB 88; fingertip x 83.8). Generate S, M, L as the male p5, p50, p95 size sets and use adjustable straps.
- **Forest measures two things with a ruler:** (1) hand length, wrist crease to middle fingertip, hand flat; (2) hand breadth across the knuckle heads of index and little fingers. Why these two: length drives every length and the finger reach; breadth drives the wrist and finger widths. (Wrist circumference is a better width predictor but needs a tape.)
- Lengths: L = L50 x HL/193. Widths and depths: W = W50 x HB/88, or the shrunk form W = W50 + r (sigma_W/sigma_HB)(HB - HB50) with r about 0.55 to 0.65 (G). Overwrite the PIP and DIP widths with his measured finger widths if he can read them; they set the splint fit.
- Check after sizing: index tip x = 0.434 x HL (C), wrist crease x = -(0.602 x HL - 0.052 x HL) = -0.55 x HL (C).

## Script (percentiles and Pearson r, not run)

`python3 -I ansur_stats.py ANSUR-II-MALE-Public.csv ANSUR-II-FEMALE-Public.csv out.json` loads every column whose name contains hand, wrist, palm, finger, thumb, metacarp or digit, and writes n, mean, SD, p5, p50, p95 (np.percentile) and `np.corrcoef(var, handlength)` per sex. Note ANSUR II has only about 6 hand/wrist measurands; finger joint breadths and depths exist only in ANSUR I (Greiner 1991, S6).

## Open items

1. Allow `tools.openlab.psu.edu` and `apps.dtic.mil`, run `ansur_stats.py`, then open S5 and S6 and replace the G rows.
2. Dorsal-hand pressure pain threshold in kPa (Fischer 1987 or a dorsal algometry study).
3. Buchholz 1992 coefficients, Garrett 1971 tables, DINED, Alexander and Viktor: none opened.
4. Forest's two measurements, and ideally a PIP and DIP width.

## Sources

S1 madegooddesigns.com/tools/hand-size-chart; S2 sota2.com ANSUR II hand anthropometry page; S3 Lolli 2017 PMC5489719; S4 Buchholz 1992 (scilit abstract); S5 Gordon 2014 ADA611869 (not opened); S6 Greiner 1991 ADA244533 (not opened); S7 Garrett 1971 (not opened); S8 PubMed 29412078; S9 lidsen.com/journals/icm/icm-04-03-053; S10 PMC5332579; S11 doi 10.1186/1749-799X-3-27; S12 normative ROM study (paper not pinned); S13 qims.amegroups.org/article/view/137923; S14 earlier study seed.md. Full URLs and verification level per source are in `hand_data.json`.
