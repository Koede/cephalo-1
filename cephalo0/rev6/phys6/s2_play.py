"""S2 sensitivity to the coupler play, rev 6.  Stand-up (sync) with the lost motion of the coupler pin at 0, 0.02 (design value of the preloaded cone seat), 0.05, 0.1 and 0.3 mm (rev 5 model of record).
python3 s2_play.py [0.0,0.02,...]     (about 1.5 min per value; REV6_DETENT as for the other scripts)
Criteria as in s2_standup.py (written before the first run); in addition P10: the four feet share the weight within a band stated here and in the note: every foot between 5 and 20 N (ideal 12.9 N)."""
import sys, os, json
from s2_standup import *

XML = {"0.3": "cephalo0_phys_slot0p3.xml"}      # rev 6.1: cephalo0_phys.xml is now the 0.02 mm design model
XML["0.0"] = "cephalo0_phys_noslot.xml"
for v in ("0.001", "0.005", "0.02", "0.05", "0.1", "0.86"): XML[v] = "cephalo0_phys_slot%s.xml" % v.replace(".", "p")
for kk in ("1e6", "1e7", "3e7", "1e8"): XML["0.02k" + kk] = "cephalo0_phys_slot0p02_k%s.xml" % kk      # rev 6.1: 0.02 mm of play plus a coupler chain elasticity of 1 and 10 kN/mm [assumed] (slide in series, REV61_STRETCH_K)
for v in ("0.02", "0.05", "0.1"): XML[v + "s"] = "cephalo0_phys_stiff%s.xml" % v.replace(".", "p")      # "0.02s": heavier slot armature and a stiffer limit (rev 6: the 0.3 kg / 0.6 ms limit is itself about 1 mm per kN soft)


def main(plays):
    res = {}
    for pl in plays:
        R, A = run_variant("sync", xml=os.path.join(PHYS, "mjcf", XML[pl]), tag=f"_play{pl}", save=None, do_down=True)
        verdict(R, A, f"[play {pl} mm]")
        ft = list(A["foot_F_end_N"].values())
        R.check(f"[play {pl} mm] P10 every foot between 5 and 20 N", min(ft) > 5.0 and max(ft) < 20.0, f"feet {[round(v, 1) for v in ft]} N")
        A["checks"] = R.checks; res[pl] = A
        print(f"  play {pl} mm: belly {A['belly_height_mm']:.1f} mm, feet {[round(v, 1) for v in ft]} N, crank {max(A['crank_torque_peak_Nm'].values()):.2f} N m, coupler {max(A['coupler_peak_N'].values()):.0f} N, tilt {A['tilt_peak_deg']:.1f}, sag {A['unpowered_sag_mm']:.2f} mm, total {A['total_s']:.1f} s", flush=True)
        write_json("S2_play%s.json" % os.environ.get("REV6_TAG", ""), res)
    return res


if __name__ == "__main__":
    main(sys.argv[1].split(",") if len(sys.argv) > 1 else ["0.3", "0.1", "0.05", "0.02", "0.0"])
