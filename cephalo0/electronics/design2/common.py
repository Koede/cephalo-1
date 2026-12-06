"""Shared constants for the Cephalo-0 power design, design2 (reads body2/body_spec.json).  Every number is read from the repo files of the other engineers or is tagged here.

Tags: [repo file] read from that file, [calc] computed in this folder, [assumed] chosen here (stated why).
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)                    # `lib` and `cosim` resolve to the COPIES in this folder, not to the stage 1 originals
CEPHALO = os.path.dirname(os.path.dirname(HERE))
BODY_JSON = os.path.join(CEPHALO, "body2", "body_spec.json")      # design2: body2 (v1 read body/body_spec.json)
ARMS_JSON = os.path.join(CEPHALO, "arms", "actuators.json")
FLIGHT_JSON = os.path.join(CEPHALO, "flight", "flight_params.json")

BODY = json.load(open(BODY_JSON))
ARMS = json.load(open(ARMS_JSON))
FLIGHT = json.load(open(FLIGHT_JSON))

MOTOR = BODY["motor"]            # [repo body/body_spec.json]
PACK = BODY["pack"]
ROT = BODY["rotors"]
P_POLES = int(MOTOR["pole_pairs"])               # 14
KE = float(MOTOR["Ke_phase_sine_V_s_rad"])       # V s/rad, phase peak
KT = 1.5 * KE                                    # N m per A peak (Iq), sine drive, star
R_PH = float(MOTOR["R_phase_ohm"])               # 0.0425 ohm [assumed in body_spec]
L_PH = float(MOTOR["L_phase_H"])                 # 60 uH [assumed in body_spec]
OM_A = float(ROT["A"]["hover_rad_s"])
OM_B = float(ROT["B"]["hover_rad_s"])
Q_HOVER = float(ROT["hover_torque_Nm"])
KQ_A = Q_HOVER / OM_A ** 2
KQ_B = Q_HOVER / OM_B ** 2
J_A = float([b for b in BODY["bearings"] if b["rotor"] == "A"][0]["Iz"])
J_B = float([b for b in BODY["bearings"] if b["rotor"] == "B"][0]["Iz"])
RPM_MAX = 2060.0                                 # structural and design speed limit quoted by the arms and body notes [repo arms/cephalo0-arms.md]
OM_MAX_B = RPM_MAX * 2 * math.pi / 60
BUS_NOM = float(PACK["V_nom"])                   # 29.6
BUS_FULL = float(PACK["V_full"])                 # 33.6
BUS_CUT = float(PACK["V_cut"])                   # 26.4
CELLS_S = int(PACK["cells_S"])

# Pack equivalent circuit used by every simulation.  NOT from a datasheet: no cell is chosen.  See cephalo0-power.md for why these values.
PACK_CELL = dict(R0=3.5e-3, R1=1.5e-3, C1=1500.0, CAPAH=2.7, IMAXC=40.0)      # [assumed] per cell, 45C class hobby cell, 5 mohm per cell total
PACK_R_TOTAL = CELLS_S * (PACK_CELL["R0"] + PACK_CELL["R1"])                  # 40 mohm at DC

OCV_TABLE = [(0.0, 3.00), (0.02, 3.30), (0.10, 3.52), (0.25, 3.65), (0.50, 3.80), (0.75, 3.98), (0.90, 4.10), (1.0, 4.20)]   # [repo electronics/lib/models/battery.lib]


def ocv_cell(soc):
    s = max(0.0, min(1.0, soc))
    for (a, va), (b, vb) in zip(OCV_TABLE[:-1], OCV_TABLE[1:]):
        if s <= b:
            return va + (vb - va) * (s - a) / (b - a)
    return OCV_TABLE[-1][1]


def pack_models_text():
    """Text of the stage 1 battery model plus the stage 2 models, ready to paste into a deck."""
    d = os.path.join(HERE, "lib", "models")
    return "\n".join(open(os.path.join(d, f)).read() for f in ("battery.lib", "passives.lib", "devices.lib", "drivers.lib", "motors.lib",
                                                                 "sensing.lib", "comms.lib", "power_ext.lib"))


def pack_line(name="XPACK", plus="pack_p", minus="0", soc="soc", soc0=0.9, **over):
    p = dict(PACK_CELL)
    p.update(over)
    return (f"{name} {plus} {minus} {soc} LIPACK NS={CELLS_S} NP=1 CAPAH={p['CAPAH']} SOC0={soc0} R0={p['R0']} R1={p['R1']} C1={p['C1']} IMAXC={p['IMAXC']}")


def jdump(obj, path):
    with open(path, "w") as f:
        json.dump(obj, f, indent=1, default=float)


def outdir(*parts):
    d = os.path.join(HERE, *parts)
    os.makedirs(d, exist_ok=True)
    return d
