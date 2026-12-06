"""Cephalo-0 body2 (version 2): every number the body design uses, with its provenance tag.  Copy of body/body_params.py updated to rev 5 and to the power design.
Tags: [CAD] cephalo3_mockup.py / cephalo0_joints.py, [repo] a repo file, [flight] cephalo0/flight, [web] search-result text only
(page not opened), [calc] computed here, [assumed] chosen here, [recall] memory, unverified.
Units: mm, g, s unless the name says otherwise.  Frame: sphere centre at the origin, +z up, arm 0 on +x.
"""
import math, os, json, sys
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
CEPH0 = os.path.join(REPO, "cephalo0")
REV5 = os.path.join(CEPH0, "rev5")                                     # rev 5 is the CAD of record for the arms
POWER = os.path.join(CEPH0, "electronics", "design")                   # power design (boards, sims)
ARMS_PARTS = os.path.join(REV5, "stl", "parts")                        # rev 5 pocket parts (servos, crank, coupler, bolts)
ARMS_ACT = os.path.join(REV5, "arms_actuators.json")                   # rev 5 actuator table
for p in (CEPH0, os.path.join(REPO, "cephalo3"), REV5):
    if p not in sys.path: sys.path.insert(0, p)

R = 150.0                       # [CAD]
WALL = 1.2                      # shell wall, PETG [task]
SEAM_PHI = tuple(json.load(open(os.path.join(REV5, "cephalo0_joints.json")))["seam_phi_deg"])   # [CAD] 63.8, 86.6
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

# =====================================================================================================================================
# VERSION 2 ADDITIONS (2026-12-06).  Every line says where it comes from.
# =====================================================================================================================================
# ---- electronics volumes from the power design (cephalo0/electronics/design/cephalo0-power.md, boards/fit_report.json) [repo]
ESC_BOX = dict(L=51.5, W=44.0, H=12.0)         # [repo power design: parts need 51.0 x 43.4 outline, tallest part 11.6 mm incl. board] + 0.25 mm per side [assumed]
BMS_BOX = dict(L=62.0, W=30.0, H=8.0)          # [repo power design section 3: the need, not a fit; tallest part 2.7 mm + board 1.6 = 4.3 mm]
POWER_BOARD_BOX = dict(L=50.0, W=50.0, H=8.0)  # [repo body v1 and power fit report: 50 x 50 x 8 holds the power board (7.4 mm needed)]
ROTOR_BOARD = dict(OD=71.2, ID=52.0, H=8.0, H_needed=5.6)   # ring PCB around the boss [repo power fit report: 5.6 mm needed, 8 mm free by the geometry scan]
AVIONICS_STACK_Z0 = 85.5                       # [CAD v1] bottom of the three-board stack

# ---- power findings that carry numbers into the body [repo power design]
PHASE_LEAD = dict(awg=10, od_mm=3.5, n=6, length_mm=250.0)     # 10 AWG silicone, 3.5 mm OD, two motors x 3 leads [repo sizing.json phase_lead_compare]
BORE_FILL = dict(fill=0.370, limit=0.40)       # [repo sizing.json bore_fill]
ESC_LOSS_W = 8.2                               # per ESC at hover, circuit run [repo cephalo0-power.md S2 loss audit]
PACK_R_TOTAL = 0.040                           # ohm, pack + BMS switch + leads [assumed in the power design, repo: common.py PACK_R_TOTAL]
RING_COUNT_PER_ROTOR = 8                       # drum rings per rotor, v1 plan
V_LAND = 27.0                                  # V, land by this pack voltage; no BMS under-voltage cut-off in flight [repo power design]
CLIMB_ACC_AT_2060 = 1.8                        # m/s2 at the 2060 rpm rotor B limit [repo power design]
RPM_MAX_B = 2060.0                             # [repo flight / power design]

# ---- rotor bearings, version 2: wide-span preloaded pair (one bearing in the boss, one in the bell face and plate)
BRG2 = dict(span_mm=13.2, preload_N=60.0, C_N=4400.0, C0_N=3000.0, mass_g=22.0)     # C, C0 [recall] 61806-2RS class; preload [assumed]

# ---- board masses, version 2.  The power-design BOMs carry no masses.  Bottom-up check [calc]: FR4 1.6 mm = 0.296 g/cm2; ESC 51 x 44 mm = 6.6 g bare + 130 parts
# (4 x 8x10 electrolytic about 1.5 g each [assumed]) about 26 g; the v1 value 35 g is KEPT as margin.  All [assumed].
BOARD_MASS = dict(esc=35.0, power=45.0, bms=20.0, rotor=30.0, fc=12.0, radio=25.0, encoder=2.0)
