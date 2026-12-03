"""Snap-Digit fit and load checks: flight spin vs the static pod parts, the full fold/curl sweep, seat contacts, mass
properties from the CAD, and the in-flight seating (lock) ratios with the real part masses.  Writes checks.json."""
import json
import itertools
import numpy as np
import trimesh
import snapdigit as S
import snapviz as V
import clawblade as B

S.build_parts()
ROT = ["hub", "palm_cap", "skirt", "bell"]
STATIC = ["stator_base", "ring", "rod0", "rod1"]
SEARCH = 6.0
res = {}


def gap(a, b):
    v = (a ^ b).volume()
    if v > 1e-3:
        return -v                         # negative = overlap volume (mm^3)
    return a.min_gap(b, SEARCH)


# ---------------------------------------------------------------- 1. flight: one third of a turn in 3 deg steps
worst = {}
for sp in np.arange(0, 120, 3.0):
    A = S.assemble(sp, S.PRECONE, S.PRECONE, 0.0)
    blades = [A[f"prox{k}"] for k in range(3)] + [A[f"dist{k}"] for k in range(3)]
    for st in STATIC:
        for i, b in enumerate(blades):
            g = gap(b, A[st])
            key = f"blade vs {st}"
            worst[key] = min(worst.get(key, 99), g)
res["flight_spin_min_gap_mm"] = {k: round(v, 2) for k, v in worst.items()}

# ---------------------------------------------------------------- 2. internal fits at the seat (flight state)
A = S.assemble(0, S.PRECONE, S.PRECONE, 0.0)
fit = {}
fit["prox0 vs hub"] = gap(A["prox0"], A["hub"])
fit["prox0 vs palm_cap (root stop)"] = gap(A["prox0"], A["palm_cap"])
fit["dist0 vs prox0 (tongue key seat)"] = gap(A["dist0"], A["prox0"])
fit["prox0 vs pin0"] = gap(A["prox0"], A["pin0"])
fit["skirt vs bell"] = gap(A["skirt"], A["bell"])
fit["skirt vs hub"] = gap(A["skirt"], A["hub"])
A1 = S.assemble(0, S.PRECONE - 1.0, S.PRECONE, 0.0)
fit["prox0 vs palm_cap at seat-1deg (must touch)"] = gap(A1["prox0"], A1["palm_cap"])
A2 = S.assemble(0, S.PRECONE, S.PRECONE - 1.0, 0.0)
fit["dist0 vs prox0 at seat-1deg (must touch)"] = gap(A2["dist0"], A2["prox0"])
res["seat_fits_mm"] = {k: round(v, 3) for k, v in fit.items()}

# ---------------------------------------------------------------- 3. fold / curl sweep (motor stopped)
L_open = V.tendon_len(S.PRECONE, S.PRECONE)
sweep = []
worst_s = {}
for a1 in np.arange(S.PRECONE, S.FOLD1_MAX + 0.1, 8.3):
    for a2 in np.arange(S.PRECONE, S.FOLD2_MAX + 0.1, 7.8):
        u = (L_open - V.tendon_len(a1, a2)) / S.SKIRT["travel"]
        A = S.assemble(0, a1, a2, float(np.clip(u, 0, 1)))
        fing = {f"p{k}": A[f"prox{k}"] for k in range(3)}
        fing.update({f"d{k}": A[f"dist{k}"] for k in range(3)})
        pairs = []
        for k in range(3):
            for st in ["hub", "palm_cap", "skirt", "bell", "ring", "rod0", "rod1", "stator_base"]:
                pairs.append((f"finger vs {st}", A[f"dist{k}"], A[st]))
                if st not in ("hub",):
                    pairs.append((f"proximal vs {st}", A[f"prox{k}"], A[st]))
            for j in range(3):
                if j != k:
                    pairs.append(("finger vs finger", A[f"dist{k}"], A[f"dist{j}"]))
                    pairs.append(("finger vs finger", A[f"dist{k}"], A[f"prox{j}"]))
            pairs.append(("distal vs own proximal", A[f"dist{k}"], A[f"prox{k}"]))
        for name, a, b in pairs[:]:
            if name == "distal vs own proximal" and a2 <= S.PRECONE + 0.5:
                continue
            g = gap(a, b)
            if g < worst_s.get(name, (99,))[0]:
                worst_s[name] = (g, round(float(a1), 1), round(float(a2), 1))
        sweep.append(dict(a1=float(a1), a2=float(a2), u=float(u)))
res["fold_sweep_min_gap_mm"] = {k: [round(v[0], 2), v[1], v[2]] for k, v in worst_s.items()}
res["slider_u_full_curl"] = round(max(s["u"] for s in sweep), 3)
res["tendon_travel_mm_full"] = round(L_open - V.tendon_len(S.FOLD1_MAX, S.FOLD2_MAX), 2)


# ---------------------------------------------------------------- 4. mass properties from the CAD
def mprops(m, rho):
    me = m.to_mesh()
    t = trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts))
    return t.volume * rho * 1e-3, t.center_mass               # g, mm


RHO = 1.30            # CF-PETG g/cm^3 -> g per 1000 mm^3
mp, cp = mprops(S.PARTS["proximal"], RHO)
Ad = S.apply(S.PARTS["distal"], S.knuckle_T(S.PRECONE))
md, cd = mprops(Ad, RHO)
tape_vol = S.TAPE_T * (S.TAPE_W * (S.R_K0 - S.TAPE_BOND[0]) + S.TAPE_WAIST * (S.TAPE_BOND[1] - S.R_K0))
m_tape = tape_vol * 7.85e-3
m_epoxy, m_tendon = 0.12, 0.03
# outboard of the tape root: distal + tape outboard + epoxy share
m_out = md + S.TAPE_T * S.TAPE_WAIST * (S.TAPE_BOND[1] - S.R_K0) * 7.85e-3 + 0.06
r_out = (md * cd[0] + (m_out - md) * 0.5 * (S.R_K0 + S.TAPE_BOND[1])) / m_out
z_out = cd @ np.array([0, 0, 1.0])
m_blade = mp + md + m_tape + m_epoxy + m_tendon
r_blade = (mp * cp[0] + md * cd[0] + (m_tape + m_epoxy) * 50.0) / m_blade
res["mass_g"] = dict(proximal=round(mp, 2), distal=round(md, 2), tape=round(m_tape, 2), blade_total=round(m_blade, 2),
                     hub=round(mprops(S.PARTS['hub'], RHO)[0], 2), palm_cap=round(mprops(S.PARTS['palm_cap'], RHO)[0], 2),
                     skirt=round(mprops(S.PARTS['skirt'], RHO)[0], 2), ring=round(mprops(S.PARTS['ring'], RHO)[0], 2))

# ---------------------------------------------------------------- 5. flight loads with the CAD masses (proof speed)
rpm = B.RPM_MAX * B.OVERSPEED
w2 = B.omega(rpm) ** 2
Fk = m_out * 1e-3 * w2 * r_out * 1e-3                       # N on the tape
Fr = m_blade * 1e-3 * w2 * r_blade * 1e-3                   # N on the root pin
tb = B.thrust_dist(B.T_FAN / 3) * (rpm / B.RPM_MAX) ** 2
rg = B.R_GRID * 1e3
Ma_k = (tb[rg >= S.R_K0] * (rg[rg >= S.R_K0] - S.R_K0)).sum() * B.DR          # N mm
Ma_r = (tb * (rg - S.R_PIN)).sum() * B.DR
# precone seating moment: CF on the outboard mass times its height above the hinge line (precone geometry)
Mcf_k = Fk * (r_out - S.R_K0) * np.sin(np.radians(S.PRECONE))
Mcf_r = Fr * (r_blade - S.R_PIN) * np.sin(np.radians(S.PRECONE))
tape_stress = Fk / (S.TAPE_WAIST * S.TAPE_T)                 # MPa
pin_shear = Fr / (2 * np.pi * 1.0 ** 2)                      # M2 steel pin, double shear, MPa
lug_bear = Fr / (2.0 * S.LUG_W)                              # printed lug on a bare M2 pin, MPa
lug_bear_brass = Fr / (3.0 * S.LUG_W)                        # with a 3 mm OD brass tube bushing
tongue_F = (Mcf_k - Ma_k) / (S.R_K1 - S.R_K0 + 1.0)          # N at the key
tongue_s = tongue_F * (S.R_K1 - S.R_K0) / (7.5 * 2.0 ** 2 / 6)
res["flight_loads_proof"] = dict(
    rpm=round(rpm), F_tape_N=round(Fk, 1), F_root_pin_N=round(Fr, 1), tape_stress_MPa=round(tape_stress),
    tape_SF=round(B.UTS_TAPE / 1e6 / tape_stress, 2), pin_shear_MPa=round(pin_shear), lug_bearing_MPa_printed=round(lug_bear),
    lug_bearing_MPa_brass_bush=round(lug_bear_brass), thrust_moment_knuckle_Nmm=round(Ma_k, 1),
    thrust_moment_root_Nmm=round(Ma_r, 1), seat_moment_knuckle_Nmm=round(Mcf_k, 1), seat_moment_root_Nmm=round(Mcf_r, 1),
    lock_knuckle=round(Mcf_k / Ma_k, 2), lock_root=round(Mcf_r / Ma_r, 2), key_force_N=round(tongue_F, 1),
    tongue_stress_MPa=round(tongue_s, 1))
tm = B.tape_moments()
res["tape_moments_Nmm_est"] = {k: round(v * 1e3, 1) for k, v in tm.items() if k.startswith("M")}
res["tape_fold_stress_MPa"] = round(tm["fold_stress"] / 1e6)

json.dump(res, open("checks.json", "w"), indent=1, default=float)
print(json.dumps(res, indent=1, default=float))
