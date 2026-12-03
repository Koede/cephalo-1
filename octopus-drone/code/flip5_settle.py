"""Settle paths into the docking layout (refan_pose.json; arm 0 = clasp arm at the docking sim's start pose):
A from its upright flight pose (qA), B from the end of the flip.  -> flip5_settle.npz"""
import json, numpy as np
import flip5_path as FP
import assemble_video as AV
import dock_video as V
V.PARTS = V.Parts()
RF = json.load(open("refan_pose.json"))
qcl = AV.clasp_q(0.0)
TA = np.array([np.radians(q) for q in RF["A"]]); TA[0] = qcl["A"]
TB = np.array([np.radians(q) for q in RF["B"]]); TB[0] = qcl["B"]
z = np.load("flip5_path.npz")
QA0 = np.tile(FP.QA, (8, 1))
SA = FP.settle(QA0, TA, 0.0, name="A")
SB = FP.settle(z["Q"][-1], TB, np.pi, name="B")
np.savez("flip5_settle.npz", A=SA, B=SB)
