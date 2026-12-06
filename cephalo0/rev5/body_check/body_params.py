"""Cephalo-0 body: every number the body design uses, with its provenance tag.
Tags: [CAD] cephalo3_mockup.py / cephalo0_joints.py, [repo] a repo file, [flight] cephalo0/flight, [web] search-result text only
(page not opened), [calc] computed here, [assumed] chosen here, [recall] memory, unverified.
Units: mm, g, s unless the name says otherwise.  Frame: sphere centre at the origin, +z up, arm 0 on +x.
"""
import math, os, json, sys
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))        # rev 5 copy: this folder is cephalo0/rev5/body_check
CEPH0 = os.path.dirname(HERE)                                         # rev5: holds the rev 5 cephalo0_joints.json (seams)
for p in (CEPH0, os.path.join(REPO, "cephalo3")):
    if p not in sys.path: sys.path.insert(0, p)

R = 150.0                       # [CAD]
WALL = 1.2                      # shell wall, PETG [task]
SEAM_PHI = tuple(json.load(open(os.path.join(CEPH0, "cephalo0_joints.json")))["seam_phi_deg"])   # [CAD] 63.8, 86.6
SEAM_GAP_DEG = 0.5              # [CAD]
SLOT_GAP = 1.5                  # [CAD]
SLOT_TOL_DEG = math.degrees(SLOT_GAP / R)    # [calc] the arm sits 1.5 mm clear of the slot edge at R = 150 -> 0.573 deg

# ---- densities, g/cm3
RHO = dict(PETG=1.27,           # [repo flight/params.py 1270 kg/m3]
           Al=2.70,             # 6061-T6 [recall]
           steel=7.85, brass=8.5, CFRP=1.5, FR4=1.85,   # [task statement]
           NdFeB=7.5,           # [recall]
           PC=1.2)              # polycarbonate lens [recall]

# ---- tie planes: the exit-hinge pin axes [CAD cephalo0_joints.py pin_points]
Z_TIE_A, RHO_HINGE_A = -85.52, 117.71
Z_TIE_B, RHO_HINGE_B = -30.25, 142.32
PULL_A, PULL_B = 2081.0, 1822.0          # N, blade root pull at hover [flight blade_loads_out.txt]
LIFT_M_A, LIFT_M_B = 1.77, 1.61          # N m per blade at the exit hinge [flight]
DZ = Z_TIE_B - Z_TIE_A                   # 55.27 mm: B stack = A stack shifted up

# ---- motor (CubeMars RO80 KV105 class frameless outrunner).  Search-result text only: [web] store.cubemars.com / robotshop listings
MOTOR = dict(
    name="CubeMars RO80 KV105 (with Hall), frameless outrunner",
    mass_g=352.0,               # [web] "Standard (with Hall)" listing; Lite version 265 g
    KV_rpm_per_V=105.0,         # [web]
    KT_vendor=0.087,            # N m/A [web]
    rated_torque=1.3, peak_torque=4.0,   # N m [web]; rated 15 A, peak 50 A
    rated_V=48.0, rated_A=15.0, peak_A=50.0,   # [web]
    OD=80.0,                    # [assumed from the model name RO80; the drawing was not read]
    stator_OD=64.0, stator_ID=38.0, stator_h=20.0,      # [assumed]
    bell_h=36.0,                # [assumed] includes room for the encoder under the bell face
    stator_frac=0.58,           # [assumed] share of the mass that stays fixed
    pole_pairs=14,              # [assumed] not in the search text; MN8014 is 36N42P = 21 pp [web]
    R_ll=0.085,                 # ohm line to line [assumed: MN8012 KV100 85 mohm is in a search result [web]; RO80 not found]
    L_ll=120e-6,                # H line to line [assumed]
    therm_cap_J_per_K=160.0,    # [assumed] 352 g x 0.45 J/gK
    Rth_K_per_W=2.5,            # [assumed] conduction into the mast and hub, no air flow
)
_ke_ll = 60.0 / (2 * math.pi * MOTOR["KV_rpm_per_V"])        # V s/rad, line to line peak [calc from KV]
MOTOR["Ke_ll"] = _ke_ll                                        # 0.0909
MOTOR["Ke_phase_sine"] = _ke_ll / math.sqrt(3)                 # 0.0525 phase peak, sine EMF (FOC)
MOTOR["Ke_phase_trap"] = _ke_ll / 2                            # 0.0455 flat-top, for the co-sim library BLDC SHAPE=0
MOTOR["KT_sine_per_Apk"] = 1.5 * MOTOR["Ke_phase_sine"]        # N m per A phase peak (q axis)
MOTOR["R_phase"] = MOTOR["R_ll"] / 2
MOTOR["L_phase"] = MOTOR["L_ll"] / 2

# ---- pack: 8S LiPo, 2.7 Ah, scaled from the HRB 6S 4000 mAh 100C listing (590 g, 135x42x49 mm, 88.8 Wh) [web]
PACK = dict(cells_S=8, cells_P=1, cap_Ah=2.7, V_nom=29.6, V_full=33.6, V_cut=26.4,
            Wh=2.7 * 29.6, mass_g=531.0, size=(135.0, 42.0, 44.0),    # [calc] 150.5 Wh/kg from the HRB listing; shape [assumed]
            R0_cell=0.004, R1_cell=0.002, C1=1500.0,                  # ohm, ohm, F per cell [assumed]
            I_cont_A=80.0, fuse_A=100.0)

SERVO = dict(name="STS3215-class bus servo", mass_g=55.0, dims=(45.2, 24.7, 35.0),    # [repo joint-study/sim/servos.py]
             stall_Nm_12V=2.94, no_load_rad_s=4.7, backlash_deg=0.5)

# ---- stack geometry, rotor A (z in mm).  Rotor B = A shifted by DZ.
STACK = dict(
    plate_t=4.0, plate_r=36.0, plate_hole_r=16.5,
    boss_h=14.0, boss_ri=21.0, boss_ro=25.0, boss_flange_r=33.0, boss_flange_t=2.0,
    brg=dict(ID=30.0, OD=42.0, B=7.0, C_N=4400.0, mass_g=22.0),    # 61806-2RS class [recall]
    mast_ro=15.0, mast_ri=12.0,
    sleeve_ro=19.0, sleeve_ri=15.0,
    mag_ring=(24.0, 30.0, 3.9), enc_gap=1.5,
    drum=dict(ring_r=24.0, sleeve_ro=28.0, brush_ro=21.0, L=16.0),
)
