"""Electronics budget (R3b): harness drops, motor path, brake, fuse, charge, ADC dividers, pod packing.  python3 -I elec_calc.py
Tags: L looked up (sources in mech_iface_spec.md), C calc, G guess."""
import numpy as np
# ---- wire resistance (ohm/m, copper at 20 C, standard AWG table values, C)
awg = {24: 0.0842, 26: 0.1339, 28: 0.2128, 30: 0.3386}
# ---- motor path
Vm, Rm_stall_I = 6.0, 1.6                       # Pololu 997: 6 V, extrapolated stall 1.6 A (L, bom_verified.md S1,S3)
R_motor = Vm / Rm_stall_I
L_pod_to_rocker, L_rocker_to_seat = 0.30, 0.12  # m of wire, one way (design routing, G)
R_wire = awg[26] * (L_pod_to_rocker + L_rocker_to_seat) * 2     # out and back
R_drv = 0.36 / 2                                 # DRV8833 HS+LS 360 mOhm, two bridges paralleled (G: not read from the datasheet)
R_rock = 0.05 + 0.05                             # two microswitch contacts in the loop (G)
R_pogo = 2 * 0.045                               # two pogo+pad (L 40 mOhm max + 5 G)
R_path = R_wire + R_drv + R_rock + R_pogo
print("motor %.2f ohm; path: wire %.3f + driver %.3f + switch %.3f + pogo %.3f = %.3f ohm" % (R_motor, R_wire, R_drv, R_rock, R_pogo, R_path))
for Icap in (1.1, 1.35):
    print("  current %.2f A: path drop %.2f V (%.0f %% of 6 V); motor sees %.2f V; path loss %.2f W" % (Icap, Icap * R_path, 100 * Icap * R_path / Vm, Vm - Icap * R_path, Icap ** 2 * R_path))
print("  hard stall with no chop: %.2f A" % (Vm / (R_motor + R_path)))
# ---- cell and fuse
for Im in (1.1, 1.35, 1.6):
    for Vc in (3.7, 3.3):
        Ic = Vm * Im / 0.85 / Vc
        print("  motor %.2f A -> cell %.2f A at %.1f V (%.1f C of the 300 mAh cell; 30C = 9 A L)" % (Im, Ic, Vc, Ic / 0.3))
print("  fuse 3 A NANO2 fast acting 0451003: 125 V, 6.10 x 2.69 mm (L, Littelfuse listing via search); cell draw at the 1.1 A cap 2.1 A = %.0f %% of rating (derating rule of thumb 75 %%, G)" % (2.1 / 3 * 100))
print("  cold resistance read as 22.7 mohm (G: table row garbled) -> drop %.0f mV at 2.1 A" % (0.0227 * 2.1 * 1e3))
# ---- short-circuit: cell internal resistance guess 80 mohm -> fault current
Rint = 0.080
print("  dead short at the cell terminals: %.0f A (cell R %g ohm, G) -> fuse and the protection board must open it; 30C cell can source far above the fuse" % (3.7 / (Rint + 0.0227 + 0.02), Rint))
# ---- brake
ke = 0.157                                       # V*s/rad = kt (C from bom_verified.md)
for rpm in (70, 115, 210):
    w = rpm * 2 * np.pi / 60
    E = ke * w
    print("  brake from %3d rpm: back-EMF %.2f V, short-circuit brake current %.2f A, torque %.3f N*m (bench-measure the stop time)" % (rpm, E, E / R_motor, ke * E / R_motor))
# ---- rocker contact rating check
print("  NKK M2025/M2028 DPDT rocker: 0.1 A at 28 VDC (L, datasheets.com listing via search) -> cannot switch 1.1 A; use two Omron D2F (general, 2 A 30 VDC per Omron catalog table via search) under one rocker arm")
# ---- pod packing: footprints mm (L x W), BOM S* values.  INA219 carrier (25.6 x 20.4) is NOT in the pod: 50 mohm low-side shunt + XIAO ADC instead (G, resolution to check)
parts = dict(cell=(67.3, 11.8), prot=(35, 8), xiao=(21, 17.5), drv=(20.3, 12.7), boost=(15.2, 15.2), chg=(24, 19), fuse=(6.1, 2.7), shunt=(3.2, 1.6))
area = sum(a * b for a, b in parts.values())
PL, PW = 104.0, 44.0
print("\npod %g x %g outer, 2 mm walls: inner %g x %g = %.0f mm2; parts footprint %.0f mm2 (PCM board stacked on the cell) -> fill %.0f %%" % (PL, PW, PL - 4, PW - 4, (PL - 4) * (PW - 4), area - 35 * 8, 100 * (area - 35 * 8) / ((PL - 4) * (PW - 4))))
rows = [("row A (ulnar, y -9..-24)", ["cell", "boost", "fuse"]), ("row B (radial, y -24..-44)", ["chg", "xiao", "drv", "shunt"])]
for n, items in rows:
    L = sum(parts[i][0] for i in items) + 3 * (len(items) - 1); W = max(parts[i][1] for i in items)
    print("  %s: %s length %.1f (limit %g) width %.1f" % (n, "+".join(items), L, PL - 4, W))
print("  heights: cell 6.1 + PCM 2.2 = 8.3; charger 7.2; boost 5.6; XIAO 3.5 (G) -> inner height 9.0, lid 1.6, floor 1.6: outer 12.2, use 13.0")
print("  mass: cell 8.3 + XIAO 4 + DRV 1.0 + boost 1.5 + charger 3 + PCM ~1 (G) + fuse/shunt 0.5 = %.1f g electronics; shell and lid printed (G 25 g)" % (8.28 + 4 + 1 + 1.5 + 3 + 1 + 0.5))
# ---- ADC dividers (looked up ratio S27: 27k/100k into 3.3 V at 4.2 V)
for Rtop, Rbot, Vmax in ((27e3, 100e3, 4.2), (47e3, 100e3, 3.2)):
    print("divider %gk/%gk: %.2f V out at %.1f V in; load %.0f uA" % (Rtop / 1e3, Rbot / 1e3, Vmax * Rbot / (Rtop + Rbot), Vmax, Vmax / (Rtop + Rbot) * 1e6))
print("  tester range 0..4.2 V at 3.3 V ADC full scale; a 9 V block is out of range (G, use the 27k/100k only for 1S and AA/AAA)")
# ---- charging: MCP73831 I = 1000 V / R_prog (L: SparkFun hookup guide via search summary)
for Ichg in (0.30, 0.15):
    print("charge %.2f A = %.2f C of the 300 mAh cell: R_prog %.0f ohm; time to 4.2 V about %.1f h (CC/CV, G)" % (Ichg, Ichg / 0.3, 1000 / Ichg, 0.3 / Ichg * 1.3))
print("  cell BT2.0 charge to 4.35 V is allowed (L, BETAFPV), charger ends at 4.2 V (L, bom_verified.md S25): about 6 % of capacity unused, accepted for life and safety")
# ---- laser on M+/M- through a bridge and LDO: current and thermal
Vdrive = 4.5; Il = 0.035
print("laser module from the motor pins: drive %.1f V DC, bridge drop 0.5 V x2 not needed with a 2-diode OR: LDO 3.3 V from >= 4.0 V; laser 35 mA max (L Picotronic); LDO dissipation %.0f mW" % (Vdrive, (Vdrive - 0.4 - 3.3) * Il * 1e3))
# ---- strain relief: length change of a wire pair routed on a drum of radius r around the MCP axis over -20..+90 deg
for r in (13.0, 16.0):
    print("hinge cable on a drum r %.0f: path change %.1f mm over 110 deg; service loop needed >= that (bend radius >= 6x OD = %.1f mm for a 1.0 mm ribbon, G)" % (r, r * np.radians(110), 6 * 1.0))
