"""S2 sensitivity to the coupler play: stand-up (sync) with the lost motion of the coupler pin at 0 (rev 5 rigid coupler), +-0.05 mm and +-0.15 mm (the model of record, 0.3 mm total).   python3 s2_slot.py   (about 2 min)"""
import os, sys, json
from s2_standup import *
XML = {"play 0": "cephalo0_phys_noslot.xml", "play 0.1 mm": "cephalo0_phys_slot0p05.xml", "play 0.3 mm": "cephalo0_phys.xml"}


def main(which=None):
    res = {}
    for name, f in XML.items():
        if which and name not in which: continue
        R, A = run_variant("sync", xml=os.path.join(PHYS, "mjcf", f), tag=f"_{name.replace(' ', '_')}", save=None, do_down=False)
        res[name] = A
        print(f"  {name}: belly {A['belly_height_mm']:.1f} mm, feet {[round(v, 1) for v in A['foot_F_end_N'].values()]} N, crank {max(A['crank_torque_peak_Nm'].values()):.2f} N m, coupler {max(A['coupler_peak_N'].values()):.0f} N, sag {A['unpowered_sag_mm']:.2f} mm, end swings {A['q_end_deg']}", flush=True)
    write_json("S2_slot_sensitivity.json" if not which else f"S2_slot_{'_'.join(w.replace(' ', '') for w in which)}.json", res)
    return res


if __name__ == "__main__":
    main(sys.argv[1].split(",") if len(sys.argv) > 1 else None)
