"""Figure: exact overlap volume of the B-rotor arm hub (a3_seg0) with the A-rotor lock housing and cam sleeve L2 versus relative rotor angle (body3, propeller pose)."""
import re, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
D = "/home/user/cephalo-1/cephalo0/review_mech_elec/"
def load(fn):
    xs, ys = [], []
    for l in open(D + fn):
        m = re.search(r"@ (\d+) deg .* overlap ([\d.]+) mm3", l)
        if m: xs.append(int(m.group(1))); ys.append(float(m.group(2)))
    return xs, ys
fig, ax = plt.subplots(figsize=(7, 3.6))
for fn, lab, c in (("rev_pair_fine_housing.txt", "A lock housing L2 (arm 0)", "#1b6ca8"), ("rev_pair_fine_cam.txt", "A cam sleeve L2 (arm 0)", "#d9822b")):
    x, y = load(fn); ax.plot(x, y, "o-", ms=3, label=lab, color=c)
ax.set_xlabel("B rotor angle relative to A (deg), propeller pose, body3 + rev 6.1 arms"); ax.set_ylabel("exact overlap with B arm 3 hub (mm3)")
ax.set_title("Cephalo-0: B rotor hub crosses the A rotor lock hardware (also at +180 deg with arm 1)", fontsize=9)
ax.legend(); ax.grid(alpha=.3); fig.tight_layout(); fig.savefig(D + "rev_fig_crossing.png", dpi=130)
print("ok")
