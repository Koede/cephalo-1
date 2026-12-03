"""Rev D kit checks: claw-bar shapes per role, keeper shapes, kit spools in place against frame / keepers / own servo / all claw bars."""
import numpy as np, json
import hand3_design as H, hand3_cad as C, hand3_pack2 as P2, hand3_kit as K
from hand3_finger import app, T, rot
rep = {}; F = P2.pack_frame2(); faz = C.follower_az(); SZ = H.design()["sizing"]
bars = {}
for c, a in zip(H.CHANNELS, faz): bars.setdefault(c["role"], []).append(app(C.claw_bar(c, a), T(rot("z", -c["az"]))))
rep["bar_xor_within_role_mm3"] = {r: round(max((L[0] - m).volume() + (m - L[0]).volume() for m in L), 3) for r, L in bars.items()}
rep["bar_xor_base_vs_spread_mm3"] = round((bars["base"][0] - bars["spread"][0]).volume() + (bars["spread"][0] - bars["base"][0]).volume(), 2)
kk = [P2.keeper(c) for c in H.CHANNELS]
kr = [app(k, T(rot("z", -c["az"]), [0, 0, -P2.Z_TIER[c["tier"]][0]])) for k, c in zip(kk, H.CHANNELS)]
rep["keeper_xor_max_mm3"] = round(max((kr[0] - k).volume() + (k - kr[0]).volume() for k in kr), 3)
w = dict(frame=0.0, keepers=0.0, bars=0.0, servo_own=0.0)
for c in H.CHANNELS:
    rs = SZ[c["role"]]["spool_r"]; z0 = P2.Z_TIER[c["tier"]][0] + 0.35; r1 = H.PACK["spool_r_pos"] - 2.0
    s = app(K.spool(rs, bore=max(K.SPLINE_TRY)).rotate([0, 90, 0]).translate([r1 + 0.2, 0, z0 + 11.6]), T(rot("z", c["az"])))
    w["frame"] = max(w["frame"], (s ^ F).volume()); w["keepers"] = max(w["keepers"], max((s ^ k).volume() for k in kk))
    w["servo_own"] = max(w["servo_own"], (s ^ P2.servo_box(c)).volume())
    for c2, a in zip(H.CHANNELS, faz):
        for p in (0, H.HUB["follow_travel"]): w["bars"] = max(w["bars"], (s ^ app(C.claw_bar(c2, a), T(t=[0, 0, -p]))).volume())
rep["kit_spool_overlap_mm3"] = {k: round(v, 3) for k, v in w.items()}
# TPU link fits the bar slot (3.4 wide, 4.0 deep); spool cord capacity: one layer turns on the drum width
rep["link_end_block_mm"] = 3.0; rep["bar_slot_mm"] = H.BAR["slot"]
rep["spool_turns_needed"] = {r: round(SZ[r]["travel"] / (2 * np.pi * SZ[r]["spool_r"]), 2) for r in ("base", "middle", "spread")}
rep["spool_turns_room_1layer"] = round(1.6 / H.CORD_D, 1)
print(json.dumps(rep, indent=1)); json.dump(rep, open("hand3_kit/kit_check.json", "w"), indent=1)
