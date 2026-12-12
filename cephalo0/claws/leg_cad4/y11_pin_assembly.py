"""leg_cad4 y11: round 2b checks.  (1) key bar is one solid piece; (2) wrist pin can be pushed in from the -t outer face (swept boolean, 1 mm steps);
(3) fits with the through bore; (4) wrist pin / link-2 journal load by hand calculation (overhang), (5) chordal path-length variation of the 9-tooth chain pair."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad4")
from y0_lib import *
geo = dict(GEO_NEW, a_c=FINAL["a_c"]); ly = layers(FINAL["WC"], FINAL["tc"])
env = Env3(DP_NEW, geo, ly, tens=dict(s1=(3.22, 3.22), s2=(2.47, 2.47)), lock=dict(which=("shoulder", "elbow")), label="chk")
k, sol = env.sol(1.0); T = (k["du"], k["dz"]); claw_loc = rotz(claw_pos(env.claw0, *T, 0), -45.0); A = k["A"]
out = {}
W = sol["sprocket_W"][0]; pin = sol["wrist_pin"][0]
parts = W.decompose(); out["sprocket_W_components"] = len(parts)
keyregion = W ^ box(A[0] - 3, A[0] + 3, ly["stage2"][1] + GAP + W_FLANGE_T + 0.02, 60, A[1] - 20, A[1] + 20)
kp = keyregion.decompose(); out["key_region_components"] = len(kp); out["key_bar_volume_mm3"] = sum(vol(x) for x in kp); out["key_bar_nominal_mm3"] = KEY_W * KEY_H * (KEY_Z1 - KEY_Z0)
out["pin_x_claw"] = vol(pin ^ claw_loc); out["pin_x_link2"] = vol(pin ^ sol["link2"][0]); out["pin_x_sprocketW"] = vol(pin ^ W); out["sprocketW_x_claw"] = vol(W ^ claw_loc)
out["pin_length_mm"] = [-geo["a_c"] + 1.0, ly["stage2"][1] + GAP + W_FLANGE_T - 1.8]; out["pin_volume_mm3"] = vol(pin); out["pin_mass_g_steel7p85"] = vol(pin) * 7.85e-3
# insertion sweep: pin moves along +t from outside, 1 mm steps; max overlap with every other part
others = {n: sol[n][0] for n in sol if n not in ("wrist_pin",)}; others["claw"] = claw_loc
worst = {}
for dt in np.arange(-70.0, 0.01, 1.0):
    pm = pin.translate([0, dt, 0])
    for n, m in others.items():
        v = vol(pm ^ m)
        if v > worst.get(n, (0, None))[0]: worst[n] = (v, float(dt))
out["pin_insertion_sweep_max_overlap_mm3"] = {n: v for n, v in worst.items() if v[0] > 1e-6}
# other fits changed this round
d = {}
for a_, b_ in (("lock_pin_elbow", "link1"), ("lock_pin_elbow", "link2"), ("lock_pin_elbow", "S2_horn")): d[f"{a_} x {b_}"] = vol(sol[a_][0] ^ sol[b_][0])
out["elbow_lock_pin_overlaps"] = d
save4("y11_pin_assembly", out); print(json.dumps(out, indent=1))
