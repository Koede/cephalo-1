"""Cephalo-0 body3 (version 3): every number the body design uses, with its provenance tag.  Copy of body2/body_params.py updated to rev 6 (canted hinges, swing pockets, L1 on the -y face, O5 L0 bolts), the design2 boards and the new park.
Tags: [CAD] cephalo3_mockup.py / cephalo0_joints.py, [repo] a repo file, [flight] cephalo0/flight, [web] search-result text only
(page not opened), [calc] computed here, [assumed] chosen here, [recall] memory, unverified.
Units: mm, g, s unless the name says otherwise.  Frame: sphere centre at the origin, +z up, arm 0 on +x.
"""
import math, os, json, sys
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
CEPH0 = os.path.join(REPO, "cephalo0")
REV5 = os.path.join(CEPH0, "rev5")                                     # rev 5 (kept for the pocket-part STL and parts_spec.json, which rev 6 did not regenerate)
REV6 = os.path.join(CEPH0, "rev6")                                     # rev 6 is the CAD of record for the arms (canted hinges, features, pocket, cutters)
POWER = os.path.join(CEPH0, "electronics", "design")                   # power design (boards, sims)
ARMS_PARTS = os.path.join(REV5, "stl", "parts")                        # rev 5 pocket parts (servos, crank, coupler; bolts come from rev6_features.bolt_solids)
ARMS_SEGS6 = os.path.join(REV6, "mjcf", "parts")                       # rev 6 segments, pins, bushes in the stowed frame (one file per part, _x2 = arms 0 and 2 / 1 and 3 of the group)
ARMS_ACT = os.path.join(REV5, "arms_actuators.json")                   # rev 5 actuator table
for p in (CEPH0, os.path.join(REPO, "cephalo3"), REV5, REV6):
    if p not in sys.path: sys.path.insert(0, p)
# rev 6 keeps the module API of rev 5 under new names; alias them so that every `import rev5_joints / rev5_features` in this folder gets rev 6 (as rev6/mjcf/INTERFACE.md prescribes)
import rev6_joints as _J6; sys.modules["rev5_joints"] = _J6
import rev6_features as _F6; sys.modules["rev5_features"] = _F6

R = 150.0                       # [CAD]
WALL = 1.2                      # shell wall, PETG [task]
SEAM_PHI = tuple(json.load(open(os.path.join(REV5, "cephalo0_joints.json")))["seam_phi_deg"])   # [CAD] 63.8, 86.6 (rev 6 keeps 63.847 / 86.574 as the seam reference, rev6_config.json seam_ref)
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
    pole_pairs=21,              # [web] one third-party listing (rev 7 swap; was 14 [assumed]); CubeMars page not opened
    R_ll=0.120,                 # ohm line to line [web] vendor search text (rev 7 swap; was 0.085 [assumed])
    L_ll=103e-6,                # H line to line [web] vendor search text (rev 7 swap; was 120e-6 [assumed])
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
PACK = dict(cells_S=8, cells_P=1, cap_Ah=3.3, V_nom=29.6, V_full=33.6, V_cut=26.4,   # rev 7 swap: GNB 3300 mAh 8S 100C [web rotorama listing, 549 g]
            Wh=3.3 * 29.6, mass_g=549.0, size=(135.0, 42.0, 44.0),    # [calc] 150.5 Wh/kg from the HRB listing; shape [assumed]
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
ESC_BOX_V2 = dict(L=51.5, W=44.0, H=12.0)      # body2 value, kept for the record: it does NOT hold the design2 ESC board (55.5 x 46.9 x 11.6 mm)
ESC_BOARD = dict(L=55.5, W=46.9, H=11.6)       # [repo electronics/design2/cephalo0-power2.md section 7: own packer, bank caps 10 mm + board 1.6 mm]
ESC_WALL = 1.5                                 # [repo design2 section 7, assumed there]: wall of the housing
ESC_BOX = dict(L=ESC_BOARD["L"] + 2 * ESC_WALL, W=ESC_BOARD["W"] + 2 * ESC_WALL, H=ESC_BOARD["H"] + 2 * ESC_WALL)   # 58.5 x 49.9 x 14.6 [calc, equals the design2 figure]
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

# =====================================================================================================================================
# VERSION 3 ADDITIONS (2026-12-06): rev 6 arms, design2 boards, new park, pose sensing.  Every line says where it comes from.
# =====================================================================================================================================
_cfg6 = json.load(open(os.path.join(REV6, "rev6_config.json")))
CANT_DEG = dict(A=16.860, B=-14.335)           # [repo rev6 note: exit hinge A, swing hinge B, about the outward radial line]
PROP_STOP_DEG = dict(A=-63.233, B=-87.453)     # [repo rev6 INTERFACE.md]
LEG_END_A_DEG = -134.515                       # [repo rev6 INTERFACE.md]
POCKET_TARGET_MM3 = dict(A=2177.0, B=1105.0)   # [task statement; rev 6 values]  A on -y, B on +y
COUPLER_WINDOW = dict(x=(113.8, 120.9), y=(25.5, 33.7), z=(-92.1, -81.8), vol_mm3=66.47)   # [repo rev6 section 5.3, A arm stowed frame]
HOVER_TRIM_16 = dict(rpm_A=1744.0, rpm_B=2045.0, torque_Nm=2.74, mass_kg=5.26, source="rev6/phys6/out/inc_sweep.json")   # [sim]

# ---- rev 6 lock bush and housing (B lock path drawn here): see body_housings.py
SKIN_IN = 148.8                                # [calc] inner skin radius R - WALL

# ---- ESC housing: board + 1.5 mm wall, 2 mm Al plate (heat path), see body_calcs.py section 9
ESC_MOUNT = dict(plate_t=2.0, plate_pad=1.0, gap_to_shell_min=1.17)     # [assumed] plate; [repo power2 s7] 1.17 mm far-corner margin

# ---- electronics, v3
HOLDUP_CAP = dict(C_uF=200.0, V_rating=50.0, n=2, dia=8.0, h=12.0, note="2 x 100 uF 50 V radial electrolytic 8 x 12 mm behind a diode [assumed class; value from power2 s8: 84 uF needed, 200 uF with 2x margin]")
SENSOR_BOARD = dict(dia=22.0, h=8.0, mass_g=8.0)    # [repo power2 s7 item 3: round 22 x 8]; mass [assumed] same as the v2 flow board
ROTOR_BOARD_H = 5.6                            # [repo power2 s7: height needed]; the slot is 8 mm [repo], board centred, 1.2 mm free each side
CONN = dict(bb_stack=3.0, fpc_bend_r=1.0, wire_bend_r_factor=4.0, pcb_h=1.6)     # [assumed] board-to-board stack 3 mm, FFC bend R >= 1 mm, wire bend radius >= 4 x OD (silicone)

# ---- park, v3.  All [assumed] unless tagged.
PIN = dict(d=6.0, land_len=4.0, nose_len=6.0, nose_half_deg=15.0, tip_d=2.8, stroke=9.0, mat="17-4PH H1025", yield_MPa=1000.0,    # [recall] 17-4PH H1025 YS about 1000 MPa
           hole_clear=0.014, bush_od=8.0, mouth_d=8.0, detent_N=8.0, spring_k_N_mm=1.0, spring_pre_N=5.0)
SEAM = dict(az_deg=(143.0, 323.0), phi_deg=SEAM_PHI[0], r_pin=121.0, z_pin=None, n=2)   # [assumed] two seam locks at az 143 and 323 (8 deg beside the B spokes), r 121 mm, pins parallel to the axis; the only radius band where the two rotors' hardware separates into layers (out/probe.py)
PARK_B = dict(r_land=33.0, az_deg=90.0)        # B park pin: radial +y into the drum flange, land centre radius [assumed]
SERVO_PARK = dict(name="SCS0009-class bus servo", mass_g=14.0, dims=(23.2, 12.1, 25.3), stall_Nm=0.23, speed_rad_s=10.5, backlash_deg=1.0)   # [repo joint-study/sim/servos.py]
TOL = dict(hole_pos=0.05, bush_conc=0.02, pin_play=0.014, guide_play=0.02, axis_pos=0.05)     # mm [assumed], match-drilled in a jig
CREEP = dict(rad_s=0.3, torque_cap_Nm=0.47, cut_deg=0.15, plant_cap_Nm=1.0)     # [repo firmware cx_esc.c: park_cut_deg 0.15, park_torque 0.47; creep 0.1 to 0.3 task]
FRICTION_DRAG_Nm = 0.02                        # bearing and brush drag per rotor [assumed], sets the 3 deg coast after the cut
THETA_FIELD = dict(name="theta_mech", width_bits=16, lsb_deg=360.0 / 65536, rate_Hz=500, frame_bytes_old=16, frame_bytes_new=20)   # [calc] new ESC telemetry field
