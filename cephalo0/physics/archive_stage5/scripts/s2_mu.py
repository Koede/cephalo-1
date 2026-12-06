"""S2 sensitivity to the floor friction: stand-up (sync) at mu 0.3, 0.45 and 0.8 (the main run is mu 0.6).   python3 s2_mu.py   (about 2 min)"""
import sys, json
from s2_standup import *

def main(mus=(0.3, 0.45, 0.8)):
    res = {}
    for mu in mus:
        R, A = run_variant("sync", mu=mu, tag=f"_mu{mu}", save=None, do_down=False)
        res[str(mu)] = A
        print(f"  mu {mu}: belly {A['belly_height_mm']:.1f} mm, tilt {A['tilt_peak_deg']:.1f} deg, feet {[round(v, 1) for v in A['foot_F_end_N'].values()]} N, slip {[round(v) for v in A['foot_slip_mm'].values()]} mm, crank {max(A['crank_torque_peak_Nm'].values()):.2f} N m", flush=True)
    write_json("S2_mu_sweep.json", res)
    return res

if __name__ == "__main__":
    main()
