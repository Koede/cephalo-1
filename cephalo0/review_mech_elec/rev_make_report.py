"""Builds findings.json and cephalo0-review-mech-elec.md from rev_findings_data.py.  Run: python3 rev_make_report.py"""
import json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rev_findings_data import FINDINGS, CLAIMS, R, C
ORDER = {"stops the build": 0, "stops the flight": 1, "degrades": 2, "cosmetic": 3}
F = sorted(FINDINGS, key=lambda f: (ORDER[f["severity"]], f["id"]))
for i, f in enumerate(F, 1):
    f["rank"] = i
out = dict(review="Cephalo-0 mechanics and electronics, adversarial review", date="2026-12-06",
           reference="committed stage 6 state (git HEAD 020cc5f, read-only copies) first; then the delivered working tree: rev6 6.1, body3, design2 v3",
           severity_scale=list(ORDER), findings=F,
           claims_sampled=[dict(id=a, owner_doc=b, claim=c, checked_against=d, verdict=e) for a, b, c, d, e in CLAIMS])
json.dump(out, open(R + "findings.json", "w"), indent=1)

L = []
w = L.append
w("# Cephalo-0 review: mechanics and electronics (reviewer, adversarial)\n")
w("Date 2026-12-06. Folder `/home/user/cephalo-1/cephalo0/review_mech_elec`. Reviewer: one engineer who did not design the parts. I read and measured. I fixed nothing outside this folder.\n")
w("Tags: [CAD] [calc] [repo] [datasheet] [web] [recall] [assumed] [sim]. No datasheet was opened. Every [web] number is search-result text, not a page I read. Nothing tagged [web], [recall] or [assumed] is a fact.\n")
w("Forest's principle (2026-12-05): real electronics and real constraints, never script-posed CAD. I used the MuJoCo kinematics only to place CAD meshes. No dynamics were used for any geometry result.\n")
w("## 1. Outcome\n")
w("Two CAD interferences are real and exact. The avionics rib av_rib_2 cuts 306.5 mm3 into the stowed arm 3 tip segment (stops the build). In the propeller pose the B rotor arm hubs cross the A rotor lock housings and cam sleeves by up to 14 mm3 and 1.0 mm (stops the flight). The second one is new in body3: the body3 housing is 1778 mm3, the body2 one is 1532 mm3, and with the old one there is no overlap. The body checks missed both because they test pockets and parked poses, not whole arms or the propeller pose.\n")
w("The motor in the repo is an assumed motor. Public pages give 21 pole pairs (one listing), 120 mohm phase to phase, 103 uH and Kt 0.087 [web]. With those the copper loss goes from 77 W to 89 to 109 W, the winding reaches 119 to 144 C in a 164 s hover, and the hover time of the 8S 2.7 Ah pack falls from 2.7 min to 1.5 to 1.7 min (60 mohm pack and 85 % usable capacity, both [assumed]). The firmware has 14 pole pairs. The encoder (AS5047P class on a 28-pole ring) is not a documented use. The slip rings in the design are rated 250 to 800 rpm [web] and the rotors turn at 2045 rpm.\n")
w("My independent spool-up re-run reproduces design2's 26.4855 V bus minimum exactly at 40 mohm. At 60 mohm it is 25.95 V and the 26.4 V line fails. The thrust margin at the body3 mass is about 27 % against the repo's own 30 % rule. PETG strength by orientation is 19 to 44 MPa [web], the repo uses 45 MPa [assumed].\n")
w("What held: the ball is exact (150.000 mm) for the A segments and the shells. Hover time, the UV warning gap, the hinge pin load and the S3 co-sim number reproduce. Most of the repo's pass counts match the output files. Criteria changed after results are labelled by their authors. The failures I found are mostly gaps in what is checked, not hidden results.\n")
w("## 2. Ranked findings\n")
w("Order: stops the build, stops the flight, degrades, cosmetic. Inside a class, by how sure the evidence is and how hard the fix is. CONFIRMED means an exact calculation or a file I read. PLAUSIBLE means it rests on [web], [recall] or [assumed] input.\n")
w("| rank | id | severity | area | status | finding | owner |")
w("|---|---|---|---|---|---|---|")
for f in F:
    w(f"| {f['rank']} | {f['id']} | {f['severity']} | {f['area']} | {f['status']} | {f['title']} | {f['owner']} |")
w("")
w("## 3. The five things most likely to stop the first build\n")
top = [
 ("F02", "B rotor hub against the A rotor lock hardware", "Exact overlap 14.1 mm3 (housing) and 12.8 mm3 (cam sleeve), window 104 to 128 deg, twice per relative turn per pair. See `rev_fig_crossing.png`, `rev_pair_fine_housing.txt`. It appears with the body3 housing and not with the body2 one. The rotors cannot turn against each other as drawn."),
 ("F01", "Rib av_rib_2 in the stowed arm 3 slot", "Exact overlap 306.5 mm3, same in body2 and body3 (`rev_pair_check_rib_body3_out.txt`). The sphere cannot close with arm 3 stowed."),
 ("F03", "Motor and angle sensor are assumed", "Pole pairs 14 in the firmware (`cx_esc.c:13`) against 21 [web]. R and Kt change the copper loss by 12 to 32 W per motor and the winding temperature by 12 to 50 C (`rev_motor_thermal_out.txt`). The 28-pole ring with a 2-pole-type chip is not a documented set-up. The first spin on the bench will show it."),
 ("F04", "Slip ring speed rating", "Rated 250 to 800 rpm [web] for commodity rings, 250 to 300 rpm for the design's class. The rotors run 1744 to 2060 rpm. No sim covers wear or bounce at that speed. The ring feed carries the rotor board power."),
 ("F05", "PETG hinge bush and insert strength", "Allowable 19 to 44 MPa by orientation [web] against 45 MPa [assumed]. Insert margin 1.71 becomes 0.72 to 1.46. Bush bearing 15.6 MPa at hover, 22 MPa at 2060 rpm [calc]. Print orientation is not specified. Next in line: F06 (pack, spool-up margin 0.085 V) and F07 (thrust margin about 27 %).")]
for i, (fid, t, e) in enumerate(top, 1):
    w(f"{i}. **{fid}. {t}.** {e}")
w("")
w("## 4. Findings in detail\n")
for f in F:
    w(f"### {f['id']} ({f['severity']}, {f['area']}, {f['status']}). {f['title']}\n")
    w(f"- **Claim attacked:** {f['claim']}")
    w(f"- **What I did:** {f['did']}")
    w(f"- **Result:** {f['result']}")
    w("- **Evidence:** " + "; ".join(f"`{e}`" for e in f["evidence"]))
    w(f"- **Suggested fix:** {f['fix']}")
    w(f"- **Owner:** {f['owner']}\n")
w("## 5. What changed since the stage 6 commit (re-check of the deliveries)\n")
w("Reference: git HEAD 020cc5f (read-only copies in the scratchpad, `git archive`). I did not run any state-changing git command.\n")
w("- **rev6 6.1.** Working tree: 65 modified and 36 untracked files under rev6/ [git status, read-only]. CAD checks: HEAD 154 checks, 140 pass, 14 FAIL; 6.1: 160 checks, 158 pass, 2 FAIL [`rev6_checks.json`]. The two left are the old rotor-ring line (780.2 mm3, kept on purpose) and the open coupler lug slot (66.6 mm3). The coupler S2 model error was found and fixed in 6.1. The note itself says the chosen coupler is designed, not proven. The newest file in rev6/ is 12:35, before I started, so no later delivery changed it.")
w("- **body2.** Unchanged against HEAD. av_rib_2 vs stowed arm 3 seg 5 is present in body2 and body3 (F01). The rev6 phys MJCF in the working tree still reads its meshes from `body2/stl` (meshdir). So the rev6 sims run on the body2 housing, not on the body3 one.")
w("- **body3.** New in the working tree (284 parts, rev 6.1 arms, new park). Its lock housing L2 is 1778 mm3, body2's is 1532 mm3. That is the cause of F02. Its own checks: 61 PASS, 1 FAIL (explained), ARMS-IF 10 PASS. Last file change 12:56.")
w("- **design2 v3.** 104 modified and 61 untracked files [git status]. v3 closes the missing crystal, adds hold-up banks and body3 functions. Four FAILs stay (S4 43.3 V, S5 eFuse timing, S9 restart, S1b VPRE). Last change 14:16, before my first read. My S3 re-run reproduces its numbers exactly (F06).")
w("- **Outside my scope, changed during my review:** `firmware/src/cx_rotor.c` and tests (14:36) and `physics/plant.py` (14:30). I did not re-check them.")
w("- **Side effect of my own run (disclosed).** Importing the design2 `plant` module rewrites `design2/lib/models/av_stubs.lib`. Its mtime became 14:34. `git status` shows no content change against HEAD. I wrote nothing else outside this folder.\n")
w("## 6. Claims sampled against output files (35)\n")
w("| id | note | claim | checked against | verdict |")
w("|---|---|---|---|---|")
for a, b, c, d, e in CLAIMS:
    w(f"| {a} | {b} | {c} | {d} | {e} |")
w("")
w("Counts: matches or reproduced 16 (C01 to C07, C13, C15, C19, C20, C23, C26, C27, C28, C32); contradicted or incomplete 6 (C08, C10, C14, C17, C24, C34); criteria added or changed after a result, labelled by the author 6 (C11, C12, C16, C18, C30, C31); circular, assumed or unproven 7 (C09, C21, C22, C25, C29, C33, C35). Total 35.\n")
w("## 7. What I could not check\n")
for t in [
 "No hardware. No datasheet was opened. WebFetch of vendor pages (cubemars, robotshop) failed on the network, so every vendor number is search-result text.",
 "I did not run the CAD generators. All geometry results use the STL meshes inside the MJCF files. The exact booleans are on those meshes, not on the CAD source.",
 "I did not re-run the MuJoCo dynamics (S1, S2, S3, S6, physics T0 to T4). I read their output files.",
 "Circuit sims: only S3 was re-run with other parameters. The kill chain (FAULT_N, OC_N into TIM1_BKIN, flight MCU) was read in the notes and firmware, not re-simulated. The ring feeds and eFuses (S5, S6, s_ringfeed) were read, not re-run. The ESC and slip-ring behaviour at speed has no model to re-run.",
 "No FEA. PETG stresses are hand numbers. Creep and fatigue: no data found.",
 "Flutter and the gyroscopic couple: not recomputed. I used the body2 value (couple 9.7 N m at 2 rad/s). Tip speed 71 m/s at 2045 rpm is low Mach, so I did not expect a flutter problem, but I did not compute it.",
 "Wake interference: my wake term is a bracket (full mean B induced velocity on A). It is not a model.",
 "The meaning of the 'tail knuckle' behaviour between 1658 and 1744 rpm: not traced.",
 "26 of the 31 BOM lines with MPNs are unchecked or checked only by search; 250 lines have no MPN.",
 "The exact boolean was not run on the F15 pairs (L1 bush, L1 rod, snap covers)."]:
    w(f"- {t}")
w("")
w("## 8. Untested hardware and unproven (ranked)\n")
for i, t in enumerate([
 "RO80 motor constants (R, L, Ke, pole pairs) and the rotor angle sensor set-up. Bench spin-down and a sensor test are needed.",
 "Slip ring at 2100 rpm with the real load and life.",
 "Rotor thrust and torque at 51.6 N: one rotor on a stand at three pitch settings.",
 "Hover torque against the 3.6 N m limit with both rotors turning (wake).",
 "PETG hinge and bush strength by print orientation, with creep at 15 to 22 MPa.",
 "Zero-play coupler (cone seat, Belleville): free play under 0.02 mm and chain stiffness above 30 kN/mm. S2 depends on it.",
 "The pack: a real 8S 2.7 Ah product, its resistance at 15 % SOC and 45 A.",
 "Park pins and detent (body3): nothing built.",
 "Tail knuckles opening by centrifugal force: spin rig, 1500 to 2100 rpm.",
 "ESC watchdog reset (F11), the UV estimator on a real pack, the eFuse trip times (S5).",
 "Printed fit: tolerances of 0.2 to 0.5 mm against clearances of 0.05 to 0.5 mm in the notes."], 1):
    w(f"{i}. {t}")
w("")
w("## 9. Method and scripts (all in this folder)\n")
w("| file | what it does |\n|---|---|")
for a, b in [("rev_geom_voxel.py", "Own scanline-parity voxelizer (0.5 mm), surface-voxel lookup, EDT clearance. Poses: stowed, propeller, leg end, mid-deploy at 0.25, 0.5, 0.75 (swing only, curl first, together). Env XML, REV6_DIR, SCRATCH, OUTJSON."),
 ("rev_pair_check.py, rev_pair_check_rz.py", "Exact manifold3d overlap of one pair (static pose; with a rotor angle)."),
 ("rev_geom_sweep.py", "360 deg sweep of each rotor in the propeller pose, 6 deg steps."),
 ("rev_ball_radius.py", "Vertex-exact radius of the stowed pose."),
 ("rev_aero_bem.py", "Independent blade-element model, four polars, wake bracket."),
 ("rev_hover_time.py, rev_motor_thermal.py, rev_uv_warning.py", "Pack flight time, two-node winding temperature, UV warning gap."),
 ("rev_spoolup_pack.py", "Re-run of design2 s3 with a changed pack resistance (imports design2 code unchanged)."),
 ("rev_findings_data.py, rev_make_report.py", "Findings data; builds findings.json and this note."),
 ("rev_fig_crossing.py, rev_fig_aero_spool.py", "Figures.")]:
    w(f"| `{a}` | {b} |")
w("")
w("Figures: `rev_fig_crossing.png` (F02), `rev_fig_aero_spool.png` (F06, F07).\n")
w("Re-run example: `XML=/home/user/cephalo-1/cephalo0/body3/mjcf/cephalo0_robot.xml SCRATCH=<tmp dir> python3 rev_pair_check_rz.py a3_seg0 arm0_housing_L2 108 114 120`.\n")
w("## 10. Positive results (what held)\n")
for t in ["Ball: A segments, shell_upper and shell_cap are exactly 150.000 mm.",
 "Rotor A sweep in the propeller pose: 0 hits in 60 angles.",
 "Hover time 3.03 min against 3.06 (body2), 2.70 against 2.73 (body3).",
 "UV warning gap reproduced within 3.3 s.",
 "S3 co-sim bus minimum reproduced exactly at the design pack.",
 "A hinge pin load 1302 N against 1317.6 N. Bolt bending 363 MPa.",
 "rev6 158 of 160, S1 15 of 15, S3 26 of 29, body3 61 of 62: counts match the files.",
 "Authors label criteria changed after a result in all cases I found."]:
    w(f"- {t}")
open(R + "cephalo0-review-mech-elec.md", "w").write("\n".join(L) + "\n")
print("findings", len(F), "claims", len(CLAIMS))
