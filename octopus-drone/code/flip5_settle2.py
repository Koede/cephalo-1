"""Settle paths into the TWO-HAND docking layout: arms 0 and 4 out as hands (clasp pose), the other six arms in the
docked pose (dock_pose qA / qB: with two opposite props stopped the layout is already balanced, so no re-fan).
A from its upright flight pose, B from the end of the flip.  -> flip5_settle2.npz"""
import numpy as np
import flip5_path as FP
import assemble_video as AV
import dock_video as V
V.PARTS = V.Parts()
import claw6 as K6                      # v6: the hands end exactly in the real-arm sim's start pose (same in both drones' frames)
TA = np.tile(FP.QA, (8, 1)); TB = np.tile(FP.QB, (8, 1))
for a in (0, 4):
    TA[a] = K6.START_Q[a]; TB[a] = K6.START_Q[a]
z = np.load("flip5_path.npz")
SA = FP.settle(np.tile(FP.QA, (8, 1)), TA, 0.0, name="A", hands=(0, 4))
SB = FP.settle(z["Q"][-1], TB, np.pi, name="B", hands=(0, 4))
np.savez("flip5_settle2.npz", A=SA, B=SB)
