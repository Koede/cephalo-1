"""G2: pop-out path on real solids (manifold3d intersection volumes): lunes vs dome vs neighbours, then the two-link leg (parallelogram envelope) vs dome / own lune / other legs."""
import sys, time; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/geom")
from leg_model import *

t0 = time.time()
N2 = 128
DP = dict(theta1=15.0, phi2=80.0, L1=90.0, L2=50.0)       # design point chosen in g3_design (kept here so g2 stands alone)
EPS = 1e-3                                                # mm3: below this an intersection volume is numerical noise
DOME = dome(N2)
LUNE = [lune(k, 0.0, N2) for k in range(4)]
bis = lambda k: np.array([math.cos(math.radians(45 + 90 * k)), math.sin(math.radians(45 + 90 * k)), 0.0])


def moved(k, s, d):
    """lune k translated out along its bisector by s and down by d."""
    v = s * bis(k) + np.array([0, 0, -d])
    return LUNE[k].translate(list(v))


def vol(m):
    return m.volume() if not m.is_empty() else 0.0


def overlaps(offsets):
    """offsets: list of (s, d) per lune.  Returns max pairwise lune overlap, max lune-dome overlap (mm3)."""
    Ls = [moved(k, *offsets[k]) for k in range(4)]
    pair = 0.0
    for i in range(4):
        for j in range(i + 1, 4):
            pair = max(pair, vol(Ls[i] ^ Ls[j]))
    dm = max(vol(L ^ DOME) for L in Ls)
    return pair, dm


res = {"tags": "[CAD] = manifold3d intersection volumes on 128-segment sphere solids; EPS 1e-3 mm3 counted as zero", "design_point": DP}

# ---- T1: first-motion test of ONE lune (others and the dome static), every direction of the (out, down) quadrant and the blocked ones --------------------------
rows = []
def one_lune_test(dirvec, lam):
    m = LUNE[0].translate(list(lam * np.asarray(dirvec, float)))
    return dict(dome=vol(m ^ DOME), lune1=vol(m ^ LUNE[1]), lune2=vol(m ^ LUNE[2]), lune3=vol(m ^ LUNE[3]))
b0 = bis(0)
free = {}
for beta in (0, 15, 30, 45, 60, 90):                 # angle below horizontal of the motion, in the vertical plane through the bisector
    d = math.cos(math.radians(beta)) * b0 + np.array([0, 0, -math.sin(math.radians(beta))])
    row = {}
    for lam in (1, 10, 50, 150):
        o = one_lune_test(d, lam); row[str(lam)] = max(o.values())
    free[f"out_and_down_{beta}deg"] = row
for nm, d in (("slide_along_seam_x_only", [1, 0, 0]), ("slide_along_seam_y_only", [0, 1, 0]), ("down_only", [0, 0, -1])):
    row = {}
    for lam in (1, 10, 50, 150):
        o = one_lune_test(d, lam); row[str(lam)] = max(o.values())
    free[nm] = row
res["T1_free_directions_max_overlap_mm3_by_step_mm"] = free
blocked = {}
for nm, d in (("up", [0, 0, 1]), ("inward_along_bisector", -b0), ("toward_neighbour_1(-x)", [-1, 0, 0]), ("toward_neighbour_3(-y)", [0, -1, 0]), ("up_and_out_45", b0 * math.cos(math.radians(45)) + np.array([0, 0, math.sin(math.radians(45))]))):
    blocked[nm] = {str(l): one_lune_test(d, l) for l in (1, 5)}
res["T1_blocked_directions_overlap_mm3_by_step_mm"] = blocked
res["T1_analytic"] = ("Lune 0 = {x>=0, y>=0, z<=0} inside the ball.  Any displacement n = (nx, ny, nz) with nx>=0, ny>=0, nz<=0 moves it away from the seam planes x=0, y=0 and the dome plane z=0, so its overlap with the other "
                      "three lunes and the dome is exactly zero for every step length: the whole octant of directions out-and-down is free.  Out along the bisector is nx=ny>0.")
print("T1 done", round(time.time() - t0, 1), "s")

# ---- T2: all four lunes pop out together along the three path families to the stance offset ---------------------------------------------------------------------
st = stance(DP["theta1"], DP["phi2"], DP["L1"], DP["L2"])
S_OUT = st["A"][0] - A_C           # claw translation outward (= foot radius of the pole), mm
D_DROP = st["drop"]                # claw translation down, mm
res["stance_offset"] = dict(slide_out_mm=S_OUT, drop_mm=D_DROP, foot_radius_mm=st["rho_f"])
_ch = st["A"] - P0; HEAD_S = math.degrees(math.atan2(_ch[1], _ch[0])) % 360
def polar_offsets(t):
    A = polar_path(t, st["reach"], HEAD_S); return float(A[0] - A_C), float(-A[1])
res["stance_offset"]["chord_heading_deg_ccw"] = HEAD_S
paths = {}
def run_path(name, fn, n=21):
    mx_pair = 0.0; mx_dome = 0.0
    for t in np.linspace(0, 1, n):
        s, d = fn(t); p, dm = overlaps([(s, d)] * 4); mx_pair = max(mx_pair, p); mx_dome = max(mx_dome, dm)
    paths[name] = dict(max_lune_lune_overlap_mm3=mx_pair, max_lune_dome_overlap_mm3=mx_dome)
run_path("P1_slide_out_then_drop", lambda t: (S_OUT * min(1, 2 * t), D_DROP * max(0, 2 * t - 1)))
run_path("P2_drop_then_slide_out", lambda t: (S_OUT * max(0, 2 * t - 1), D_DROP * min(1, 2 * t)))
run_path("P3_straight_diagonal", lambda t: (S_OUT * t, D_DROP * t))
run_path("P5_polar_path_of_the_two_link_leg (folded chain rotated about the shoulder)", polar_offsets)
run_path("P4_wrong_way_slide_in_then_out (control: first 5 mm inward)", lambda t: (-5 * math.sin(math.pi * min(1, t * 2)) if t < 0.5 else S_OUT * (2 * t - 1), 0.0 if t < 0.5 else D_DROP * (2 * t - 1)))
res["T2_four_lunes_pop_out_together"] = paths
print("T2 done", round(time.time() - t0, 1), "s", paths)

# ---- T2b: how far must it slide before it can drop? ---------------------------------------------------------------------------------------------------------
res["T2b_min_slide_before_drop"] = dict(
    solids_only_mm=0.0,
    note="the dome has a flat base and the lunes are octants: a straight drop of any depth has zero overlap (T1 down_only), so on the solids alone the slide may be zero.  A zero slide puts all four poles on the axis (a monopod), "
         "so the slide is set by the stance, not by a collision.",
    chain_limited_formula="s >= (P0u - A0u) - sqrt((L1+L2)^2 - d^2), the two-link chain must still reach: A0u = a_c = 15 mm, P0u = 150 mm")
cl = {}
for d in (10, 20, 40, 60, D_DROP):
    dd = DP["L1"] + DP["L2"]
    s_min = max(0.0, (P0[0] - A_C) - math.sqrt(max(dd ** 2 - d ** 2, 0.0)))
    cl[f"drop={d:.0f}"] = float(s_min)
res["T2b_min_slide_before_drop"]["chain_limited_min_slide_mm_for_drop_d"] = cl

# ---- T3: the leg chain on the straight diagonal path (parallelogram envelope boxes) ----------------------------------------------------------------------------
W_LINK, T_LINK, END_CUT = 14.0, 24.0, 6.0      # tangential width, in-plane thickness of link + parallelogram bar (10 + 14 offset), trimmed at both pin ends by END_CUT [assumed]
def chain_solid(E, A, azim=45.0):
    def lb(p, q):
        p = np.asarray(p, float); q = np.asarray(q, float); u = (q - p) / np.linalg.norm(q - p)
        return link_box(p + u * END_CUT, q - u * END_CUT, W_LINK, T_LINK, azim)
    return lb(P0, E) + lb(E, A)

def sweep(path_fn, up=True, n=21):
    """path_fn(t) -> attach point A (u, z).  Elbow on the left of the chord (arch) when up=True."""
    dome_union = None; lune_union = None; rec = []
    for t in np.linspace(0, 1, n):
        A = path_fn(t); E = ik2(P0, A, DP["L1"], DP["L2"], up=up)
        if E is None: rec.append(dict(t=float(t), A=[float(A[0]), float(A[1])], reach_ok=False)); continue
        s_, d_ = float(A[0] - A_C), float(-A[1])
        ch = chain_solid(E, A)
        od = ch ^ DOME; ol = ch ^ moved(0, s_, d_)
        on = max(vol(ch ^ moved(k, s_, d_)) for k in (1, 2, 3))
        oc = vol(ch ^ ch.rotate([0, 0, 90]))
        rec.append(dict(t=float(t), A=[float(A[0]), float(A[1])], elbow=[float(E[0]), float(E[1])], reach_ok=True, chain_dome=vol(od), chain_own_lune=vol(ol), chain_neighbour_lunes=on, chain_vs_next_leg=oc))
        if not od.is_empty(): dome_union = od if dome_union is None else dome_union + od
        if not ol.is_empty():
            back = ol.translate([-v for v in (s_ * bis(0) + np.array([0, 0, -d_]))])
            lune_union = back if lune_union is None else lune_union + back
    bb = lune_union.bounding_box() if lune_union is not None else None
    bd = dome_union.bounding_box() if dome_union is not None else None
    ok = [r for r in rec if r.get("reach_ok")]
    return dict(steps=rec, reachable_all_steps=len(ok) == len(rec), n_unreachable_steps=len(rec) - len(ok),
                dome_relief_union_mm3=vol(dome_union) if dome_union is not None else 0.0, own_lune_groove_union_mm3=vol(lune_union) if lune_union is not None else 0.0,
                own_lune_groove_bbox_mm=[float(x) for x in bb] if bb else None, dome_relief_bbox_mm=[float(x) for x in bd] if bd else None,
                max_chain_dome_mm3=max([r.get("chain_dome", 0) for r in ok] or [0]), max_chain_own_lune_mm3=max([r.get("chain_own_lune", 0) for r in ok] or [0]),
                max_chain_neighbour_lunes_mm3=max([r.get("chain_neighbour_lunes", 0) for r in ok] or [0]), max_chain_vs_next_leg_mm3=max([r.get("chain_vs_next_leg", 0) for r in ok] or [0]),
                deepest_elbow_below_claw_top_mm=max([r["A"][1] * -1 * -1 - r["elbow"][1] for r in ok] or [0]))

A0v = np.array([A_C, 0.0]); A_s = st["A"]
P_diag = lambda t: A0v + t * (A_s - A0v)
P_polar = lambda t: polar_path(t, st["reach"], HEAD_S)
P_slide_drop = lambda t: A0v + np.array([(A_s[0] - A_C) * min(1, 2 * t), -(-A_s[1]) * max(0, 2 * t - 1)])
P_drop_slide = lambda t: A0v + np.array([(A_s[0] - A_C) * max(0, 2 * t - 1), A_s[1] * min(1, 2 * t)])
chains = {}
chains["polar_path_elbow_arch"] = sweep(P_polar)
chains["straight_diagonal_elbow_arch"] = sweep(P_diag)
chains["slide_then_drop_elbow_arch"] = sweep(P_slide_drop)
chains["drop_then_slide_elbow_arch"] = sweep(P_drop_slide)
static = {}
for up in (True, False):
    E = ik2(P0, A0v, DP["L1"], DP["L2"], up=up); ch = chain_solid(E, A0v)
    static["elbow_down_into_lune (continuous branch to the arch stance)" if up else "elbow_up_into_dome (other branch: ends as an inboard-pointing knee, not the sketch)"] = dict(
        elbow=[float(E[0]), float(E[1])], bulge_mm=float(abs(E[1])), into_dome_mm3=vol(ch ^ DOME), into_own_lune_mm3=vol(ch ^ LUNE[0]), chain_volume_mm3=vol(ch), chain_vs_next_leg_mm3=vol(ch ^ ch.rotate([0, 0, 90])))
res["T3_leg_chain_paths"] = {k: {kk: vv for kk, vv in v.items() if kk != "steps"} for k, v in chains.items()}
res["T3_closed_state_static"] = static
res["T3_chain_steps_polar"] = chains["polar_path_elbow_arch"]["steps"]
res["T3_assumptions"] = f"link envelope = box {W_LINK} mm tangential x {T_LINK} mm in-plane (link 10 mm + parallelogram bar offset 14 mm) [assumed]; each link trimmed {END_CUT} mm at both pin ends; shoulder pin at the rim (150, 0) [assumed]; attach 15 mm from the spine [assumed]"
# per-leg and total cost
dr = chains["polar_path_elbow_arch"]
res["T3_cost_per_leg_mm3"] = dict(dome_interior_relief=dr["dome_relief_union_mm3"], lune_top_groove=dr["own_lune_groove_union_mm3"], four_legs_dome=4 * dr["dome_relief_union_mm3"], four_legs_lune=4 * dr["own_lune_groove_union_mm3"],
                                  lune_volume_mm3=LUNE[0].volume(), groove_fraction_of_lune_solid=dr["own_lune_groove_union_mm3"] / LUNE[0].volume())
save("g2_popout", res)
print("T3 done", round(time.time() - t0, 1), "s")
print(json.dumps({k: res[k] for k in ("T2_four_lunes_pop_out_together", "T3_leg_chain_paths", "T3_closed_state_static", "T3_cost_per_leg_mm3", "stance_offset")}, indent=1))

