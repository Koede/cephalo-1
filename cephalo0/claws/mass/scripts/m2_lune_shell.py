"""M2a: mass of one claw = a 90 deg lune of the lower hemisphere of the R = 150 mm ball (one eighth of the sphere).
Hollow shell, wall t on every face (curved skin, flat quarter-disc top, two flat quarter-disc side faces (meridian planes)), PETG 1.27 g/cm3 [repo body3 parts list].
Method: manifold3d booleans (outer lune minus inner lune offset inward by t on every face) and an analytic check.
Also gives: skin-only (curved face + top, open sides), infill sensitivity, solid lune.
Writes results/m2_lune_shell.json.  Run: PYTHONDONTWRITEBYTECODE=1 python3 m2_lune_shell.py
"""
import sys, json, os, math
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import numpy as np
import manifold3d as m3d

OUT = "/home/user/cephalo-1/cephalo0/claws/mass/results"
R = 150.0            # mm  ball radius [repo legs_up note: ball R = 150 mm]
RHO = 1.27           # g/cm3 PETG [repo body3 parts_table: 'PETG 1.27']
SEG = 256

def lune(r, off, zcut):
    """sphere radius r, lower hemisphere cut at z = zcut (<=0), quadrant x >= off, y >= off (the wedge 0..90 deg, planes moved inward by off)"""
    s = m3d.Manifold.sphere(r, SEG)
    B = 1000.0
    keep = m3d.Manifold.cube((B, B, B), False).translate((off, off, zcut - B))       # x >= off, y >= off, z <= zcut
    return s ^ keep

def vol(m): return m.volume()

V_solid = vol(lune(R, 0.0, 0.0))
V_solid_analytic = math.pi * R ** 3 / 6.0
res = dict(R_mm=R, rho_g_cm3=RHO, rho_prov="[repo] body3 parts_table PETG 1.27 (solid, no print-gap knockdown)",
           V_solid_cm3=V_solid / 1e3, V_solid_analytic_cm3=V_solid_analytic / 1e3,
           solid_mass_g_each=V_solid / 1e3 * RHO,
           mesh_check_pct=100 * (V_solid / V_solid_analytic - 1))

# areas [calc analytic]
A_curved = math.pi * R ** 2 / 2.0       # 1/4 of the hemisphere area 2 pi R^2
A_top = math.pi * R ** 2 / 4.0          # quarter disc
A_side = math.pi * R ** 2 / 4.0         # quarter disc (meridian plane, x>=0 or y>=0 side of the lower hemisphere), two of them
res["areas_mm2"] = dict(curved=A_curved, top_quarter_disc=A_top, side_quarter_disc_each=A_side, closed_total=A_curved + A_top + 2 * A_side)
res["height_mm"] = R

rows = {}
for t in (1.2, 1.5, 2.0, 2.5, 3.0):
    outer = lune(R, 0.0, 0.0)
    inner = lune(R - t, t, -t)                  # every face moved inward by t
    shell = outer - inner
    Vs = vol(shell); Vi = vol(inner)
    # skin only: curved skin + top plate, no flat side faces: (outer lune minus sphere r-t) restricted; plus top plate t thick under z=0 inside
    # analytic: curved skin volume of 1/8 sphere = (pi/6)(R^3 - (R-t)^3); top plate t x quarter disc of radius R-t
    V_skin = (math.pi / 6.0) * (R ** 3 - (R - t) ** 3)
    V_top = t * math.pi * (R - t) ** 2 / 4.0
    V_open = V_skin + V_top
    rows[f"{t}"] = dict(t_mm=t, shell_closed_cm3=Vs / 1e3, shell_closed_g=Vs / 1e3 * RHO, interior_cm3=Vi / 1e3,
                        skin_plus_top_open_sides_cm3=V_open / 1e3, skin_plus_top_open_sides_g=V_open / 1e3 * RHO,
                        four_claws_closed_g=4 * Vs / 1e3 * RHO)
res["shell_by_wall"] = rows

# infill sensitivity at 2 mm wall: interior filled to fraction f (volume fraction of PETG in the interior)
t = 2.0
Vi = rows["2.0"]["interior_cm3"]; Vs = rows["2.0"]["shell_closed_cm3"]
inf = {}
for f in (0.0, 0.03, 0.05, 0.10, 0.20, 1.0):
    g = (Vs + f * Vi) * RHO
    inf[f"{f:.2f}"] = dict(infill_fraction=f, mass_each_g=g, four_claws_g=4 * g)
res["infill_sensitivity_2mm"] = inf
res["infill_note"] = ("f = share of the hollow interior filled with PETG by volume (e.g. gyroid at 3 to 20 %). f = 1.0 is a fully SOLID lune: "
                      "it is a negative result, 4 solid claws would weigh about 9 kg, so claws can only be hollow shells, optionally with a light infill or a solid tip plug.")

# tip plug: solid PETG cone near the pole inside the shell, height h from the pole (for floor contact load) [assumed]
plug = {}
for h in (15.0, 25.0, 40.0):
    # solid lune portion below z = -(R - h): volume of the lune cap  (1/4 of a spherical cap of height h): V_cap = pi h^2 (3R - h)/3 ; lune share = 1/4 of the lower hemisphere cap
    V_cap = math.pi * h * h * (3 * R - h) / 3.0 / 4.0
    plug[f"{h:.0f}"] = dict(height_mm=h, solid_volume_cm3=V_cap / 1e3, mass_g=V_cap / 1e3 * RHO)
res["tip_plug_solid_option_g"] = plug
res["tip_plug_note"] = "solid lune cap of height h at the pole, bonds to the shell; upper bound for the plug (a plug that is itself hollow weighs less)"

# for comparison: today's lower hemisphere shell in body3 [CAD]
parts = json.load(open("/home/user/cephalo-1/cephalo0/body3/out/parts_table.json"))
cap = [p for p in parts if p["name"] == "shell_cap"][0]["mass_g"]
band = [p for p in parts if p["name"] == "shell_band"][0]["mass_g"]
res["today_lower_hemisphere_shell_g"] = dict(shell_cap=cap, shell_band=band, sum=cap + band, wall_mm=1.2, prov="[CAD] body3 parts_table.json, 1.2 mm wall with the arm slots cut")
res["provenance"] = "[calc] manifold3d volume of the boolean model (256 segments) checked against analytic volume; wall thickness [assumed] 2 mm (1.2 mm = today's shell wall [repo], 1.5/2.5/3 mm sensitivity)"
json.dump(res, open(f"{OUT}/m2_lune_shell.json", "w"), indent=1)

print(f"solid lune {V_solid/1e3:.1f} cm3 (analytic {V_solid_analytic/1e3:.1f}, mesh err {res['mesh_check_pct']:.3f} %) -> {res['solid_mass_g_each']:.0f} g each")
for k, r in rows.items():
    print(f"t={k}: closed shell {r['shell_closed_g']:.1f} g each, 4x {r['four_claws_closed_g']:.0f} g; skin+top (open sides) {r['skin_plus_top_open_sides_g']:.1f} g; interior {r['interior_cm3']:.0f} cm3")
for k, r in inf.items():
    print(f"infill {k}: {r['mass_each_g']:.0f} g each, {r['four_claws_g']:.0f} g for four")
print(plug)
