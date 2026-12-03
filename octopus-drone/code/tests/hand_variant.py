"""Hand parameter set used by the full-robot hand sims (hand3_params.py: mass, COM; hand3_mj.py: cords, springs, pull order).

Default = hub C exactly as hand3/hand3_hubc.json + hand3/hand3_design.py give it.  Everything can be overridden, so a changed
hand can be re-tested without editing the sim files:

  H3_VARIANT=C | C2 | <file.json>      a built-in variant or a JSON file with any of the keys below
  H3_SET='{"mass_g": 380, ...}'        inline JSON, applied on top (shovel_test.py builds this from its options)

Keys (all optional, missing ones keep the hub C value):
  name            label
  mass_g          hand mass, g                      (hub C: hand3_hubc.json mass.total)
  com_mm          COM from the arm's spigot face    (hub C: com_from_spigot)
  levers_mm       {"lag", "k1", "k2", "k3"}: cord offset at the lag pin and cord lever at each knuckle, mm
  pretension_Nm   {"lag", "k1", "k2", "k3"}: return spring / extensor torque at angle 0, N m
  rings           {"base": [joints], "curl": [joints]}: which joints each ring's cord runs over (a joint a cord passes on its axis is left out)
  order           "base_first" (hub C), "curl_first", "together", or {"base": [u0, u1], "curl": [u0, u1]} = each ring's share of the closing time
  ring_force_N    {"base": {"stall", "rated"}, "curl": {...}}: cord force per finger at servo stall / rated, N
  tpu_k_N_per_mm  {"base", "curl"}: series stiffness of each cord's TPU link (default: peak force needed / stretch_mm, as hand3_hubc.sizing)
  stretch_mm      TPU link stretch at the peak force (hub C: 2.0)
  preload         hold preload as a fraction of the rated cord force (0.7)
  open_deg        {"lag", "k1", "k2", "k3"}: the open pose the hand starts in (47, 35, 0, 0)
  spool_r_mm      ring servo spool radius (4.0): only used for the travel check printed by summary()
"""
import os, sys, json, copy
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); H3 = os.path.join(HERE, "hand3")
if H3 not in sys.path: sys.path.insert(0, H3)
import hand3_design as H

JOINTS = ("lag", "k1", "k2", "k3")
MAX_DEG = dict(lag=H.SPREAD_MAX, k1=H.FOLD_MAX[0], k2=H.FOLD_MAX[1], k3=H.FOLD_MAX[2])
ORDERS = dict(base_first=dict(base=(0.0, 0.5), curl=(0.45, 0.55)),         # (start, width) in closing time; hub C as coded in hand3_mj.Fingers.close
              curl_first=dict(curl=(0.0, 0.5), base=(0.45, 0.55)),
              together=dict(base=(0.0, 1.0), curl=(0.0, 1.0)))
BUILTIN = {
    "C": {},
    # C2 (under evaluation): the base ring's cord also wraps the tip (it passes K2 on its axis); the curl ring only folds K2.
    "C2": dict(name="C2", rings=dict(base=["lag", "k1", "k3"], curl=["k2"])),
}


def hub_c():
    """The hub C numbers from the design files (None if hand3_hubc.json is not there)."""
    try: HC = json.load(open(os.path.join(H3, "hand3_hubc.json")))
    except Exception: return None
    return dict(name="C", mass_g=HC["mass"]["total"], com_mm=HC["com_from_spigot"],
                levers_mm=dict(lag=HC["e_lag"], k1=HC["levers"][0], k2=HC["levers"][1], k3=HC["levers"][2]),
                pretension_Nm=dict(lag=HC["lag_spring_Nm"], k1=HC["ext_k1_Nm"], k2=HC.get("ext_k2_Nm", 0.004), k3=HC.get("ext_k3_Nm", 0.02)),
                rings=dict(base=["lag", "k1"], curl=["k2", "k3"]), order="base_first",
                ring_force_N=dict(base=dict(stall=HC["base"]["F_stall_finger"], rated=HC["base"]["F_rated_finger"]),
                                  curl=dict(stall=HC["curl"]["F_stall_finger"], rated=HC["curl"]["F_rated_finger"])),
                tpu_k_N_per_mm=dict(base=HC["base"]["tpu_k"], curl=HC["curl"]["tpu_k"]), stretch_mm=HC["stretch"], preload=0.7,
                open_deg=dict(lag=H.SPREAD_MAX, k1=35.0, k2=0.0, k3=0.0), spool_r_mm=HC["spool_r"])


def _merge(a, b):
    for k, v in b.items():
        if isinstance(v, dict) and isinstance(a.get(k), dict) and k not in ("rings", "order"): _merge(a[k], v)
        else: a[k] = copy.deepcopy(v)
    return a


def peak_need(V, ring):
    """Cord force per finger a ring needs for the 5 N fingertip requirement (as hand3_hubc.sizing: the worst of its knuckles), N."""
    need = dict(zip(("k1", "k2", "k3"), H.joint_torques(H.F_TIP_PEAK)))
    return max((need[j] / (V["levers_mm"][j] * 1e-3) for j in V["rings"][ring] if j != "lag"), default=0.0)


def load(spec=None, extra=None):
    """Resolved variant: hub C, then the built-in / file named by spec (default: env H3_VARIANT), then extra (default: env H3_SET)."""
    V = hub_c()
    if V is None: return None
    base_rings = copy.deepcopy(V["rings"])
    spec = os.environ.get("H3_VARIANT", "C") if spec is None else spec
    over = BUILTIN[spec] if spec in BUILTIN else json.load(open(spec))
    _merge(V, over)
    if extra is None and os.environ.get("H3_SET"): extra = json.loads(os.environ["H3_SET"])
    if extra: _merge(V, extra)
    for r in ("base", "curl"):
        V["rings"][r] = [j for j in JOINTS if j in V["rings"][r]]                 # fixed order along the finger
        assert all(j in JOINTS for j in V["rings"][r])
    assert not set(V["rings"]["base"]) & set(V["rings"]["curl"]), "a joint is on both rings' cords"
    V["windows"] = ({r: list(w) for r, w in ORDERS[V["order"]].items()} if isinstance(V["order"], str)
                    else {r: [float(w[0]), float(w[1]) - float(w[0])] for r, w in V["order"].items()})     # ring -> [start, width]
    assert set(V["windows"]) == {"base", "curl"} and all(w[1] > 0 for w in V["windows"].values())
    explicit_k = dict(over.get("tpu_k_N_per_mm", {})); explicit_k.update((extra or {}).get("tpu_k_N_per_mm", {}))
    for r in ("base", "curl"):                    # a ring whose cord was re-routed gets its TPU link re-sized the hub C way, unless given
        if V["rings"][r] != base_rings[r] and r not in explicit_k:
            V["tpu_k_N_per_mm"][r] = round(peak_need(V, r) / V["stretch_mm"], 1)
    return V


def summary(V):
    """Static numbers for a variant: ring travel, spool angle, cord force needed / available, tension at which each joint starts to move."""
    out = {}
    for r in ("base", "curl"):
        trav = sum(V["levers_mm"][j] * np.radians(MAX_DEG[j]) for j in V["rings"][r]) + V["stretch_mm"]
        need = peak_need(V, r)
        out[r] = dict(joints=V["rings"][r], travel_mm=round(float(trav), 1), spool_deg=round(float(np.degrees(trav / V["spool_r_mm"]))),
                      F_peak_need_N=round(float(need), 1), F_stall_N=V["ring_force_N"][r]["stall"], margin=round(V["ring_force_N"][r]["stall"] / need, 2) if need else None,
                      tpu_k_N_per_mm=V["tpu_k_N_per_mm"][r],
                      start_tension_N={j: round(V["pretension_Nm"][j] / (V["levers_mm"][j] * 1e-3), 1) for j in V["rings"][r]})
    out["travel_sum_mm"] = round(out["base"]["travel_mm"] + out["curl"]["travel_mm"], 1)
    return out


if __name__ == "__main__":
    for name in (sys.argv[1:] or ["C", "C2"]):
        V = load(name, {}); print(name, json.dumps(V)); print("  ", json.dumps(summary(V)))
